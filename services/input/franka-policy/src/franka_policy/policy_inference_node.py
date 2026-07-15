import gc
import os
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.qos import (
    QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float32
from geometry_msgs.msg import PoseStamped
from std_srvs.srv import Trigger
from franka_msgs.msg import FrankaRobotState

# Reuse franka-vr's IK verbatim (design §2/§5.5): an absolute-Cartesian policy
# action becomes a bounded q_target through the SAME mujoco DLS solver + mapper
# the VR path uses — identical motion clamping and safety. No new IK math.
from franka_ik import QPIKSolver, TeleopMapper, normalize_euler, pose_to_xyz_euler

from franka_policy.chunk_buffer import ChunkBuffer
from franka_policy.config import PolicyConfig
from franka_policy.obs_builder import build_state, encode_jpegs, stale_roles
from franka_policy.action_convert import (
    action_to_pose7,
    action_to_q_target,
    action_to_pos_quat,
    compute_pose_err,
    rate_limit_gripper,
    select_hold_target,
)
from franka_policy.transport import Observation, WebsocketMsgpackClient, FakeTransport

# The DROID-trained policy's state/actions are in the polymetis
# ``panda_hand_tcp`` frame -- flange + 0.1034 m along the hand's LOCAL Z
# (panda_arm_tcp.urdf: panda_link7 -> Tz(0.107) -> panda_link8 -> Rz(-45deg) ->
# panda_hand -> Tz(0.1034) -> panda_hand_tcp). This is the TRAINING frame, not
# a tunable, so it's a module constant rather than a config key: every IK/FK
# solver this node builds (primary and state-FK) must be pinned to
# the ``wrist_tcp_site`` MJCF site (see fr3.xml) for state/action to agree with
# training. VR teleop is untouched -- it keeps the default ``wrist_site``.
POLICY_EE_SITE = "wrist_tcp_site"

# RT-appropriate QoS for the streaming control + state loop: a late/duplicate
# joint sample is worse than a dropped one, so BEST_EFFORT (no retransmit /
# head-of-line blocking) + KEEP_LAST depth 1 (latest only) + VOLATILE (never
# replay stale targets to a late joiner — dangerous for a robot). Byte-identical
# to franka-vr's RT_QOS so this node is a drop-in action source on the same topic.
RT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.VOLATILE,
)


class PolicyInferenceNode(Node):
    def __init__(self):
        super().__init__("franka_policy")
        # Params mirror config_policy.yml (design §8); declared with the same
        # defaults so the node is runnable without a YAML for bring-up/dry-run.
        self.declare_parameter("namespace", "fr3")
        self.declare_parameter("control_hz", 15.0)
        self.declare_parameter("endpoint", "fake")          # "fake" -> in-process stub
        self.declare_parameter("task", "")
        self.declare_parameter("cadence", "per_step")       # "per_step" (default) | "chunked_async"
        self.declare_parameter("refill_threshold", 0.5)
        self.declare_parameter("jpeg_quality", 90)
        self.declare_parameter("image_size", [480, 640])    # [H, W] (ALOHA spec)
        self.declare_parameter("gripper_invert", False)
        # Per-tick gripper-delta clamp (DROID max_gripper_delta parity); rate-limits
        # the commanded gripper to ±this of the measured position. See PolicyConfig.
        self.declare_parameter("gripper_max_delta", 0.25)
        # Output interface: "joint_target" (IK -> joint targets, default) |
        # "cartesian_pose" (skip IK, publish PoseStamped on policy/target_pose).
        self.declare_parameter("output_mode", "joint_target")
        # World-Z scene calibration (meters) added to the commanded target
        # position; positive raises the commanded pose. A CALIBRATION knob (not a
        # frame fix -- POLICY_EE_SITE handles that), for the physical table height
        # differing from the training scene. See PolicyConfig.ee_z_offset.
        self.declare_parameter("ee_z_offset", 0.0)
        # Image-staleness gate (frozen-frame incident 2026-07-03): max age
        # (seconds) of the youngest required camera frame before
        # _build_observation holds instead of feeding a frozen frame to the
        # policy alongside live proprio. <= 0 disables. See PolicyConfig.
        self.declare_parameter("max_image_age_s", 0.5)
        # "euler" (legacy 7-dim [xyz,rpy,grip]) | "rot6d" (10-dim [xyz,rot6d,grip],
        # the act_wrench_dagger_ft4 checkpoint). Selects the state/action layout.
        self.declare_parameter("action_space", "euler")
        # Per-step joint-delta clamp (rad) for the policy IK; bounds commanded
        # joint speed (clamp * control_hz) under the FR3 velocity limit. See
        # PolicyConfig.max_joint_delta. Applied to self._ik below (VR untouched).
        self.declare_parameter("max_joint_delta", 0.13)
        # camera_topics is a nested map in YAML; rclpy flattens it to dotted names.
        self.declare_parameter("camera_topics.wrist", "/wrist/zed_node/rgb/image_rect_color")
        self.declare_parameter("camera_topics.exterior_1", "/exterior_1/zed_node/rgb/image_rect_color")
        self.declare_parameter("camera_topics.exterior_2", "/exterior_2/zed_node/rgb/image_rect_color")

        self._cfg = PolicyConfig(
            namespace=self.get_parameter("namespace").value,
            control_hz=float(self.get_parameter("control_hz").value),
            # The ROS param loader does NOT expand env vars, so a YAML value of
            # "${GPU_INFER_ENDPOINT}" arrives literal; expand it here (compose
            # sets the env var). expandvars is a no-op on a plain ws:// URL.
            endpoint=os.path.expandvars(self.get_parameter("endpoint").value),
            task=self.get_parameter("task").value,
            cadence=self.get_parameter("cadence").value,
            refill_threshold=float(self.get_parameter("refill_threshold").value),
            jpeg_quality=int(self.get_parameter("jpeg_quality").value),
            image_size=list(self.get_parameter("image_size").value),
            gripper_invert=bool(self.get_parameter("gripper_invert").value),
            gripper_max_delta=float(self.get_parameter("gripper_max_delta").value),
            output_mode=self.get_parameter("output_mode").value,
            ee_z_offset=float(self.get_parameter("ee_z_offset").value),
            max_image_age_s=float(self.get_parameter("max_image_age_s").value),
            action_space=self.get_parameter("action_space").value,
            max_joint_delta=float(self.get_parameter("max_joint_delta").value),
            camera_topics={
                "wrist": self.get_parameter("camera_topics.wrist").value,
                "exterior_1": self.get_parameter("camera_topics.exterior_1").value,
                "exterior_2": self.get_parameter("camera_topics.exterior_2").value,
            },
        )
        ns = self._cfg.namespace
        self._hz = self._cfg.control_hz
        self._task = self._cfg.task

        # Stock-faithful constrained-QP IK (the only backend), pinned to the
        # policy TCP site so state/action agree with training (POLICY_EE_SITE).
        self._ik = QPIKSolver(site_name=POLICY_EE_SITE)
        # Dedicated FK solver (its OWN mujoco model) so the ROS-thread FK in
        # _on_state never races the control-thread IK solve on self._ik.
        self._fk = QPIKSolver(site_name=POLICY_EE_SITE)
        # Tighten the per-step joint-delta clamp for the POLICY path only (the VR
        # node keeps the stock 0.2). labs lacks polymetis's limit_rate/joint_vel
        # safety layer, so the stock 0.2 rad/step (=3.0 rad/s @15Hz) trips the FR3
        # `joint_velocity_violation` reflex; mjd*control_hz must stay under ~2.6
        # rad/s. Override both the scalar clamp and the per-joint array so the
        # normalization in cartesian_velocity_to_joint_velocity stays consistent.
        _mjd = float(self._cfg.max_joint_delta)
        # A5 guard: the 0.13 default keeps commanded joint speed (mjd*control_hz ~=
        # 1.95 rad/s) under droid's polymetis joint_vel cap and the FR3 hard limit.
        # The DROID value 0.2 (=3.0 rad/s @15Hz) relies on polymetis's limit_rate
        # smoothing which labs LACKS, so >=0.2 can trip `joint_velocity_violation`.
        # Warn (don't block) so it's visible in the log when raised for supervised tests.
        if _mjd >= 0.2:
            self.get_logger().warning(
                f"max_joint_delta={_mjd:.3f} >= 0.2: at {self._hz:.0f} Hz that is "
                f"{_mjd * self._hz:.2f} rad/s; without polymetis limit_rate this can trip "
                f"the FR3 joint_velocity_violation reflex. Supervised testing only "
                f"(0.13 is the validated default)."
            )
        self._ik.max_joint_delta = _mjd
        self._ik.relative_max_joint_delta = np.full(7, _mjd)
        self._mapper = TeleopMapper(self._ik, control_hz=int(self._hz),
                                    gripper_invert=self._cfg.gripper_invert)

        # Transport is the swap seam (design §5.3). Built from the configured
        # endpoint and re-pointable at runtime via the `endpoint` parameter (the
        # UI infra-target switch) — see _set_endpoint / _on_set_params.
        self._endpoint = self._cfg.endpoint
        self._transport = self._make_transport(self._endpoint)
        self.get_logger().info(f"inference endpoint: {self._endpoint!r}")

        # chunked_async re-infers below refill_threshold; per_step uses threshold
        # 1.0 so any consumed action triggers a re-infer (same code path, §6).
        self._refill_threshold = 1.0 if self._cfg.cadence == "per_step" else self._cfg.refill_threshold
        # Buffer width follows the configured ACTION width — 7 for the euler
        # layout, 10 for rot6d ([xyz, rot6d, grip]); the server returns
        # (N, action_dim).
        self._buffer = ChunkBuffer(action_dim=self._cfg.action_dim)

        self._lock = threading.Lock()
        self._cart = np.zeros(6)         # x,y,z,r,p,yaw (xyz-euler, normalized)
        self._ee_quat = np.array([0.0, 0.0, 0.0, 1.0])  # measured EE quat (xyzw); identity until first state
        self._q = np.zeros(7)
        self._dq = np.zeros(7)
        self._gripper_pct = 0.0          # measured follower gripper, in [0,1]
        self._have_state = False
        self._images = {}                # role -> latest rgb8 ndarray (H,W,3)
        # role -> time.monotonic() at arrival of the frame currently in
        # self._images[role] (image-staleness gate; see _build_observation).
        # monotonic, NOT msg.header.stamp -- the ZED node's stamp clock domain
        # is not guaranteed to agree with this node's, so age must be measured
        # against a single local clock read at both write (here) and compare
        # time (_build_observation) to be meaningful.
        self._image_ts = {}
        self._enabled = False            # engage gate; True only between start/stop
        self._episode = 0                # bumped on every start/stop; a predict()
                                         # in flight across a boundary is discarded
        self._obs_wait_log_count = 0
        self._push_log_count = 0

        # HOLD semantics (DROID/polymetis parity): the last live-published joint
        # target (and matching gripper value) since the CURRENT policy start, or
        # None if no live target has been published yet this episode. Read/written
        # only on the tick thread except the reset in _on_start/_on_stop (plain
        # attribute assignment is GIL-atomic; same unlocked pattern as `_enabled`
        # elsewhere in this class). select_hold_target() picks measured vs. last-
        # commanded from these. Reset to None on every start so a stale target from
        # a previous episode can never be replayed.
        self._last_cmd_q = None
        self._last_cmd_gripper = None

        # ---- instrumentation (latency + tick/HOLD stats; throttled logging) ----
        # Rolling per-window samples for the inference-worker latency line, logged
        # every _lat_log_every predicts (~50) then cleared. obs_build/rtt are always
        # sampled; predict_ms only when the transport reports one (may be absent,
        # e.g. FakeTransport or an older server).
        self._lat_log_every = 50
        self._lat_obs_ms = []
        self._lat_rtt_ms = []
        self._lat_predict_ms = []
        # Rolling per-window tick/HOLD counters, logged every _tick_log_every ticks
        # (~150 @ 15 Hz =~ 10 s) then cleared -- except the ongoing HOLD streak,
        # which spans windows. step_norm is ||q_target - previous q_target|| for
        # LIVE ticks only, using the same last-commanded target as the HOLD logic.
        self._tick_log_every = 150
        self._tick_count = 0
        self._tick_live_count = 0
        self._tick_hold_count = 0
        self._tick_hold_streak = 0
        self._tick_hold_streak_max = 0
        self._tick_step_norms = []
        # Image-staleness gate state (worker thread sets/clears these in
        # _build_observation / _on_stale_cameras / _on_cameras_fresh; the tick
        # thread reads _stale_camera_active, unlocked, in _record_tick -- same
        # plain-bool GIL-atomic pattern as `_enabled`). _tick_stale_hold_count is
        # a best-effort attribution: it counts HOLD ticks that land while the
        # worker's MOST RECENT _build_observation call saw a stale frame, not a
        # tick-exact causal link (the tick and inference worker are decoupled
        # threads/rates) -- good enough to separate "cameras died" from "buffer
        # underrun for some other reason" in post-run log analysis.
        self._stale_camera_active = False
        self._last_stale_warn_t = 0.0
        self._tick_stale_hold_count = 0
        # Commanded CARTESIAN delta this tick (pos_err/ori_err from the SAME
        # pose error the IK consumes -- action_convert.compute_pose_err), so a
        # throttled log line can separate "policy commands a big Cartesian
        # jump" from "IK amplifies a modest jump into a big joint step" (the
        # step_norm stat above only sees the latter). saturation counts ticks
        # where either error is already >=90% of the per-step IK clamp
        # (max_lin_delta / max_rot_delta on self._ik) -- i.e. the mapper is
        # about to clip this tick's motion.
        self._tick_cart_pos_errs = []
        self._tick_cart_ori_errs = []
        self._tick_cart_sat_count = 0

        # Decouple the control tick from IO exactly as franka-vr does: with a
        # MultiThreadedExecutor the timer (pop + IK + publish) and the state/
        # gripper/image callbacks run on separate threads, so a state/image burst
        # can't delay the tick and the tick can't starve ingestion. The blocking
        # network predict() runs on its OWN thread (below) — never on a callback
        # group — so a slow round-trip can't stall image/state callbacks either.
        self._tick_cbg = MutuallyExclusiveCallbackGroup()
        # Do not put 1 kHz robot_state FK work and 3x camera streams in one
        # mutually-exclusive group: the high-rate state callback can starve a
        # camera callback and keep observations permanently incomplete.
        self._state_cbg = MutuallyExclusiveCallbackGroup()
        self._gripper_cbg = MutuallyExclusiveCallbackGroup()
        self._image_cbg = ReentrantCallbackGroup()
        # Services on their OWN group: start_policy calls transport.reset() (a
        # network round-trip, up to the 5 s transport timeout). On the shared io
        # group that would freeze state/gripper/image ingestion for the duration;
        # a dedicated group keeps sensor callbacks flowing during a slow reset().
        self._srv_cbg = MutuallyExclusiveCallbackGroup()

        self.create_subscription(FrankaRobotState,
                                 f"/{ns}/franka_robot_state_broadcaster/robot_state",
                                 self._on_state, RT_QOS, callback_group=self._state_cbg)
        self.create_subscription(JointState,
                                 f"/{ns}/follower/gripper/joint_states",
                                 self._on_gripper, RT_QOS, callback_group=self._gripper_cbg)
        # 3× ZED rgb (raw 1280×720, rgb8) on sensor-data QoS (BEST_EFFORT): the
        # obs-builder resizes+JPEG-encodes these locally, so raw frames never hit
        # the wire (design §2/§5.6). One sub per camera role.
        for role, topic in self._cfg.camera_topics.items():
            self.create_subscription(Image, topic, self._make_image_cb(role),
                                     qos_profile_sensor_data, callback_group=self._image_cbg)

        # Control target: absolute joint positions, published DIRECTLY to the
        # franka_ros2 follower controller's input topic — the SAME topic franka-vr
        # uses (design §5.6). Only one action source may run at a time. BEST_EFFORT
        # depth-1: the 1 kHz follower only ever wants the latest target.
        self._pub_control = self.create_publisher(JointState, f"/{ns}/follower/vr/joint_states", RT_QOS)
        # The robotiq gripper_client subscribes under its 'fr3/follower/gripper'
        # namespace — the leader topic has no subscriber in this station.
        self._pub_grip = self.create_publisher(
            Float32, f"/{ns}/follower/gripper/gripper_client/target_gripper_width_percent", 10)
        # output_mode="cartesian_pose" interface contract (design Bucket B / "Interface
        # contract"): absolute EE pose target for the C++ cartesian_impedance_controller.
        #   topic : /{ns}/policy/target_pose   type: geometry_msgs/msg/PoseStamped
        #   frame : {ns}_link0 (robot base, same frame o_t_ee arrives in)
        #   units : position in meters; orientation a quaternion (scipy 'xyz' euler->quat)
        #   rate  : control_hz (15 Hz);  QoS: RT_QOS (BEST_EFFORT/KEEP_LAST(1)/VOLATILE)
        # The controller interpolates internally between poses; we never send velocities.
        # Created unconditionally (cheap); only published when output_mode==cartesian_pose.
        self._base_frame = f"{ns}_link0"
        self._pub_pose = self.create_publisher(PoseStamped, f"/{ns}/policy/target_pose", RT_QOS)

        # Engage gate (design §6): start -> reset() server temporal state + enable;
        # stop -> disable (the tick then HOLDs). std_srvs/Trigger, on the io group.
        self.create_service(Trigger, "~/start_policy", self._on_start, callback_group=self._srv_cbg)
        self.create_service(Trigger, "~/stop_policy", self._on_stop, callback_group=self._srv_cbg)
        # `task` is a live parameter (optional ~/set_task analogue): updating it at
        # runtime re-targets the language instruction without a restart.
        self.add_on_set_parameters_callback(self._on_set_params)

        self.create_timer(1.0 / self._hz, self._on_tick, callback_group=self._tick_cbg)

        # Decoupled inference worker: builds observations and calls the (blocking)
        # transport.predict, pushing chunks into the buffer. A plain daemon thread
        # — NOT a callback group — so its network stall is fully isolated from both
        # the tick and the IO callbacks.
        self._stop_event = threading.Event()
        self._worker = threading.Thread(target=self._inference_loop, name="policy_infer", daemon=True)
        self._worker.start()

    # ---- IO callbacks (io_cbg thread) -------------------------------------

    def _on_state(self, msg: FrankaRobotState):
        # v3.4.0: o_t_ee is geometry_msgs/PoseStamped (pos + quat). Convert OUTSIDE
        # the lock so the critical section is just field assignments (keeps it from
        # blocking a concurrent _on_tick / worker snapshot under the multi-threaded
        # executor). Identical to franka-vr's _on_state.
        o = msg.o_t_ee.pose.orientation
        # Keep the MEASURED EE quaternion (xyzw) too. The cartesian_pose HOLD path
        # publishes the measured pose directly as a quaternion, avoiding the
        # quat->euler->quat round trip (gimbal lock / wrap) that building HOLD from
        # `cart`'s euler would reintroduce.
        ee_quat = np.array([o.x, o.y, o.z, o.w], dtype=float)
        q = np.array(msg.measured_joint_state.position[:7])
        dq = np.array(msg.measured_joint_state.velocity[:7])
        # ★ FRAME FIX (root cause of the wrist spin + no-descent): build the state
        # cartesian_position from the wrist_tcp_site FK of the MEASURED JOINTS --
        # POLICY_EE_SITE, the polymetis panda_hand_tcp frame the DROID policy was
        # TRAINED in -- NOT the measured O_T_EE (labs' flange/wrist_site) and not
        # the flange either. Feeding a mismatched frame makes the policy's state
        # disagree with training, which spun the wrist and blocked the descent.
        # DROID builds cartesian from FK(q) too, so this matches training.
        # (self._fk has its own mujoco model, pinned to the same POLICY_EE_SITE.)
        fk_pos, fk_euler = self._fk.forward_kinematics(q)
        cart = np.concatenate([np.asarray(fk_pos, float), normalize_euler(fk_euler)])
        with self._lock:
            self._cart = cart
            self._ee_quat = ee_quat
            self._q = q
            self._dq = dq
            self._have_state = True

    def _on_gripper(self, msg: JointState):
        if msg.position:
            with self._lock:
                self._gripper_pct = float(msg.position[0])

    def _make_image_cb(self, role):
        def _cb(msg: Image):
            # COLOR ORDER (load-bearing): the labs ZED node publishes
            # rgb/image_rect_color as *bgra8* (4 ch, B,G,R,A) DESPITE the "rgb"
            # name (verified: encoding=bgra8, step=W*4). The policy was trained on
            # RGB — droid's zed_rgb_camera.py does cv2.COLOR_BGRA2RGB before
            # encode. If we forward bgra8 as-is the policy sees B/R swapped (+ a
            # stray alpha) -> consistent, deterministic WRONG motion. So reorder to
            # contiguous (H,W,3) RGB here by encoding. numpy slicing keeps cv2 off
            # the callback (the worker still does the resize+JPEG).
            buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
            enc = (msg.encoding or "").lower()
            if enc == "bgra8":
                rgb = buf[:, :, 2::-1]   # B,G,R,A -> R,G,B (drop alpha)
            elif enc == "bgr8":
                rgb = buf[:, :, ::-1]    # B,G,R   -> R,G,B
            else:                         # rgb8 / rgba8 -> take first 3 as RGB
                rgb = buf[:, :, :3]
            with self._lock:
                self._images[role] = np.ascontiguousarray(rgb)
                # Arrival timestamp for the image-staleness gate (see
                # _build_observation) -- node clock (time.monotonic()), NOT
                # msg.header.stamp: the ZED node's stamp may not share this
                # node's clock domain, so a cross-clock comparison could read
                # a live frame as stale (or worse, a dead one as fresh).
                self._image_ts[role] = time.monotonic()
        return _cb

    # ---- inference worker (dedicated thread) ------------------------------

    def _build_observation(self):
        """Snapshot the latest state + 3 frames and assemble an Observation, or
        None if we don't yet have robot state and all three cameras, OR (image-
        staleness gate) any required camera's latest frame is older than
        max_image_age_s -- see stale_roles / _on_stale_cameras.
        """
        with self._lock:
            if not self._have_state or len(self._images) < len(self._cfg.camera_topics):
                return None
            cart6 = self._cart.copy()
            grip = self._gripper_pct
            images = dict(self._images)   # shallow copy of role->ndarray refs
            image_ts = dict(self._image_ts)
            task = self._task
        # Image-staleness gate (frozen-frame incident 2026-07-03, root cause: a
        # dead ZED silently kept its LAST frame in self._images with no freshness
        # check, so the policy ran on frozen pixels + live proprio for ~90 min).
        # Ages are computed against the SAME clock (time.monotonic()) the image
        # callback stamped arrivals with -- see _make_image_cb. max_image_age_s
        # <= 0 disables the gate (stale_roles always returns []).
        ages = {role: time.monotonic() - ts for role, ts in image_ts.items()}
        stale = stale_roles(ages, self._cfg.max_image_age_s)
        if stale:
            self._on_stale_cameras(stale, ages)
            return None
        self._on_cameras_fresh()
        # Pure transforms outside the lock (resize/JPEG can take a few ms). The
        # state width follows action_space: 7 (euler) or 10 (rot6d). Observation's
        # field is still named state7 (the wire contract carries it dim-agnostic;
        # the server accepts 7 or 10).
        state = build_state(self._cfg.action_space, cart6, grip)
        jpegs = encode_jpegs(images, self._cfg.image_size, self._cfg.jpeg_quality)
        return Observation(state7=state, jpegs=jpegs, task=task)

    def _on_stale_cameras(self, stale_roles_list, ages):
        """One or more required cameras' latest frame is too old -- flip the
        stale-camera-active flag (read, unlocked, by _record_tick to attribute
        the resulting HOLD to staleness rather than a routine buffer underrun --
        same GIL-atomic-plain-assignment pattern as `_enabled` elsewhere in this
        class) and emit a rate-limited (<=1/s, NOT lifetime-capped like the
        obs-wait log) warning naming the stale role(s) and their age."""
        self._stale_camera_active = True
        now = time.monotonic()
        if now - self._last_stale_warn_t >= 1.0:
            detail = ", ".join(f"{r} frame is {ages[r]:.2f}s old" for r in stale_roles_list)
            self.get_logger().warning(f"STALE CAMERA: {detail} -- holding")
            self._last_stale_warn_t = now

    def _on_cameras_fresh(self):
        """All required cameras are within max_image_age_s. Log once (INFO),
        not every tick, when this follows a stale period -- confirms recovery
        (e.g. after a camera reboot) without spamming the log at 15 Hz."""
        if self._stale_camera_active:
            self.get_logger().info("cameras fresh again after a stale period")
            self._stale_camera_active = False

    def _inference_loop(self):
        while not self._stop_event.is_set():
            # The ENTIRE body is guarded: predict() network errors, a malformed
            # frame in _build_observation, or a non-(N,7) chunk in push() must
            # never kill this daemon thread (that would silently stop all future
            # inference while the tick HOLDs forever). On any error: log + back
            # off + keep looping. The tick keeps the stream alive regardless.
            try:
                # While disengaged the tick HOLDs; don't burn the GPU/wire.
                if not self._enabled:
                    self._stop_event.wait(0.02)
                    continue
                # Cadence gate: only (re)infer once the buffer drains below
                # threshold (chunked_async) / on every consumed action (per_step).
                if not self._buffer.should_refill(self._refill_threshold):
                    self._stop_event.wait(0.002)
                    continue
                # Latency instrumentation (Change 2b): time obs build + predict()
                # separately so a slow round-trip can be attributed to the network
                # vs. local image encode. Only sampled when a predict actually
                # happens below (obs is not None) -- see _record_latency.
                t_obs0 = time.perf_counter()
                obs = self._build_observation()
                if obs is None:
                    if self._obs_wait_log_count < 5:
                        with self._lock:
                            have_state = self._have_state
                            image_roles = sorted(self._images)
                        self.get_logger().info(
                            f"waiting for complete obs: have_state={have_state} "
                            f"images={image_roles}"
                        )
                        self._obs_wait_log_count += 1
                    self._stop_event.wait(0.02)
                    continue
                obs_ms = (time.perf_counter() - t_obs0) * 1e3
                # Capture the episode generation BEFORE the (blocking) predict so a
                # result that lands after a stop/start boundary is discarded — never
                # push a chunk computed against the previous episode's scene + the
                # pre-reset() server temporal state into the freshly-cleared buffer.
                gen = self._episode
                t_rtt0 = time.perf_counter()
                actions = self._transport.predict(obs)   # (N, state_dim) f32; may block
                rtt_ms = (time.perf_counter() - t_rtt0) * 1e3
                # last_predict_ms is an optional attribute (WebsocketMsgpackClient
                # stashes the server-reported compute time there; see transport/
                # base.py unpack_response_with_latency). Absent on FakeTransport /
                # older servers -> None, handled by _record_latency.
                predict_ms = getattr(self._transport, "last_predict_ms", None)
                self._record_latency(obs_ms, rtt_ms, predict_ms)
                with self._lock:
                    stale = (not self._enabled) or (gen != self._episode)
                if not stale:
                    self._buffer.push(actions)
                    if self._push_log_count < 5:
                        self.get_logger().info(
                            f"pushed action chunk shape={tuple(actions.shape)} "
                            f"first={np.round(actions[0], 4).tolist()}"
                        )
                        self._push_log_count += 1
            except Exception as exc:  # network stall / bad frame / bad chunk
                self.get_logger().warning(f"inference loop error, retrying: {exc}")
                self._stop_event.wait(0.05)

    def _record_latency(self, obs_ms, rtt_ms, predict_ms):
        """Accumulate one inference-cycle latency sample; every _lat_log_every
        (~50) predicts, emit ONE throttled INFO line and reset the window. Keeps
        log volume bounded -- no per-predict logging (worker thread, 15 Hz-ish)."""
        self._lat_obs_ms.append(obs_ms)
        self._lat_rtt_ms.append(rtt_ms)
        if predict_ms is not None:
            self._lat_predict_ms.append(predict_ms)
        if len(self._lat_rtt_ms) < self._lat_log_every:
            return
        obs_arr = np.asarray(self._lat_obs_ms)
        rtt_arr = np.asarray(self._lat_rtt_ms)
        msg = (
            f"inference latency (n={len(rtt_arr)}): "
            f"obs_build_ms mean={obs_arr.mean():.1f} max={obs_arr.max():.1f} | "
            f"rtt_ms mean={rtt_arr.mean():.1f} p95={np.percentile(rtt_arr, 95):.1f} "
            f"max={rtt_arr.max():.1f}"
        )
        # predict_ms (server-reported) may be short of a full window (or entirely
        # absent, e.g. FakeTransport) -- only report it, and network_ms derived
        # from it, when every sample in THIS window has one.
        if len(self._lat_predict_ms) == len(rtt_arr):
            pred_arr = np.asarray(self._lat_predict_ms)
            network_ms = rtt_arr - pred_arr
            msg += (
                f" | predict_ms mean={pred_arr.mean():.1f} max={pred_arr.max():.1f}"
                f" | network_ms mean={network_ms.mean():.1f}"
            )
        self.get_logger().info(msg)
        self._lat_obs_ms.clear()
        self._lat_rtt_ms.clear()
        self._lat_predict_ms.clear()

    # ---- control tick (tick_cbg thread, 15 Hz) ----------------------------

    def _on_tick(self):
        with self._lock:
            if not self._have_state:
                # No measured q yet -> nothing safe to publish (the follower isn't
                # operating before state flows). Same early-return as franka-vr.
                return
            robot_state = {
                "cartesian_position": np.concatenate([self._cart[:3], self._cart[3:]]),
                "ee_quat": self._ee_quat.copy(),   # measured EE quat (xyzw) for the cartesian HOLD
                "joint_positions": self._q.copy(),
                "joint_velocities": self._dq.copy(),
                "gripper_position": self._gripper_pct,
            }
        now = self.get_clock().now().to_msg()
        # Consume the buffer once (None -> HOLD); both output modes pop identically,
        # only the realization differs (joint target vs Cartesian pose). Dispatch
        # on output_mode (design Bucket B): the default joint_target path is
        # unchanged; cartesian_pose skips the arm IK and publishes a PoseStamped.
        action = self._buffer.pop() if self._enabled else None
        if self._cfg.output_mode == "cartesian_pose":
            self._tick_cartesian(now, robot_state, action)
        else:
            self._tick_joint(now, robot_state, action)

    def _tick_joint(self, now, robot_state, action):
        """Legacy path (output_mode=joint_target): absolute Cartesian action ->
        bounded q_target via the reused mujoco IK + mapper, published as absolute
        joint targets to the joint_follower_controller."""
        hold_q = robot_state["joint_positions"].tolist()
        if action is None:
            # HOLD: buffer underrun OR policy stopped. The franka_follower runs a
            # ~0.5 s watchdog that calls rclcpp::shutdown() the instant the target
            # stream goes stale (joint_follower_controller.cpp). So we must NEVER
            # stop publishing. What we republish differs (DROID/polymetis parity,
            # select_hold_target): MID-EPISODE (policy engaged AND a live target
            # has already gone out this episode) we keep converging toward the
            # LAST COMMANDED target instead of snapping back to measured q, which
            # otherwise yanks the setpoint back to the lagging arm position and
            # stutters. Before the first live action, or once stopped, this is
            # exactly the legacy measured-q hold (self._last_cmd_q is None in
            # both cases -- reset on every start in _on_start / cleared on stop).
            self._publish_hold(now, select_hold_target(self._enabled, self._last_cmd_q, hold_q))
            self._record_tick(is_live=False)
            return

        # Absolute Cartesian action -> bounded q_target via the reused IK + mapper.
        # The per-step clamp inside the mapper ramps even a distant first target
        # safely (≤ max_lin/rot_delta per 15 Hz step) — identical bound to teleop.
        # The action is UNTRUSTED model output: a row that drives the IK to raise,
        # or a NaN/Inf that survives the clamp, must never crash the tick or reach
        # the 1 kHz follower (the watchdog checks staleness, not value sanity). On
        # any failure, fall back to HOLD — never skip the publish. The gripper is
        # rate-limited (DROID parity, A2) inside action_to_q_target; invert unchanged.
        try:
            out = action_to_q_target(action, robot_state, self._ik, self._mapper,
                                     action_space=self._cfg.action_space,
                                     gripper_max_delta=self._cfg.gripper_max_delta,
                                     ee_z_offset=self._cfg.ee_z_offset)
            q_target = np.asarray(out["q_target"], dtype=float)
            if not np.all(np.isfinite(q_target)):
                raise ValueError("non-finite q_target from policy action")
        except Exception as exc:
            self.get_logger().warning(f"action->q_target failed, holding: {exc}")
            # Untrusted-action safety fallback (distinct from the routine buffer-
            # underrun HOLD above): stay conservative and hold MEASURED q, not the
            # last commanded target -- deliberately out of scope for the
            # last-commanded HOLD change, which targets the underrun-stutter case.
            self._publish_hold(now, hold_q)
            self._record_tick(is_live=False)
            return

        # Step norm vs. the previous LIVE target (instrumentation, Change 2c) is
        # computed BEFORE self._last_cmd_q is overwritten below.
        step_norm = None
        if self._last_cmd_q is not None:
            step_norm = float(np.linalg.norm(q_target - np.asarray(self._last_cmd_q, dtype=float)))

        # Commanded CARTESIAN delta this tick (distinguishes policy-commanded
        # motion from IK amplification of it, see _record_tick): recomputed
        # cheaply (pure numpy, no mujoco) from the SAME inputs action_to_q_target
        # just fed the IK -- action_to_pose7 (with ee_z_offset) + compute_pose_err
        # against the measured cartesian_position. Not threaded out of
        # action_to_q_target to keep that function's signature unchanged.
        # Exception-isolated: must never affect the publish above.
        cart_pos_err = None
        cart_ori_err = None
        try:
            pose7 = action_to_pose7(action, action_space=self._cfg.action_space,
                                    ee_z_offset=self._cfg.ee_z_offset)
            pose_err = compute_pose_err(robot_state["cartesian_position"], pose7)
            cart_pos_err = float(np.linalg.norm(pose_err[:3]))
            cart_ori_err = float(np.linalg.norm(pose_err[3:6]))
        except Exception as exc:
            self.get_logger().warning(f"cartesian delta instrumentation failed: {exc}")

        js = JointState()
        js.header.stamp = now
        js.position = q_target.tolist()
        self._pub_control.publish(js)
        self._pub_grip.publish(Float32(data=float(out["gripper_width_pct"])))
        # Track the live target/gripper just published for the next HOLD tick
        # (select_hold_target) and for the step-norm instrumentation above.
        self._last_cmd_q = q_target.tolist()
        self._last_cmd_gripper = float(out["gripper_width_pct"])
        self._record_tick(is_live=True, step_norm=step_norm,
                          cart_pos_err=cart_pos_err, cart_ori_err=cart_ori_err)

    def _tick_cartesian(self, now, robot_state, action):
        """DROID-faithful path (output_mode=cartesian_pose): publish the ABSOLUTE EE
        pose target (PoseStamped) for the C++ cartesian_impedance_controller and
        SKIP the arm IK. On underrun/stop/bad action: HOLD by publishing the
        MEASURED EE pose so the controller's internal interpolation keeps the arm
        put and its watchdog stays fed (analogue of the joint path's measured-q HOLD).
        The gripper is unchanged from the joint path: rate-limited (A2) then
        clip[0,1] + gripper_invert, on the same Float32 width-percent topic.

        ROTATION STAYS IN SO(3): the target orientation is decoded rot6d -> matrix ->
        quaternion (action_to_pos_quat) and HOLD republishes the MEASURED quaternion
        directly — neither goes through XYZ-euler. Routing rot6d through euler (as the
        joint/IK path does) reintroduces gimbal lock near pitch ~= +/-90 deg and
        +/-pi wrap flips, which showed up on hardware as the wrist tilting / failing
        to track orientation for no physical reason. Position is euler-agnostic, so
        only orientation was affected -- exactly the observed symptom."""
        xyz_meas = np.asarray(robot_state["cartesian_position"], dtype=float).reshape(6)[:3]
        quat_meas = np.asarray(robot_state["ee_quat"], dtype=float).reshape(4)
        if action is None:
            self._pub_pose.publish(self._make_pose_stamped_quat(now, xyz_meas, quat_meas))
            return
        # UNTRUSTED model output: a non-finite pose must never reach the controller.
        try:
            xyz, quat, grip = action_to_pos_quat(action, action_space=self._cfg.action_space,
                                                 ee_z_offset=self._cfg.ee_z_offset)
            if not (np.all(np.isfinite(xyz)) and np.all(np.isfinite(quat))):
                raise ValueError("non-finite pose from policy action")
        except Exception as exc:
            self.get_logger().warning(f"action->pose failed, holding: {exc}")
            self._pub_pose.publish(self._make_pose_stamped_quat(now, xyz_meas, quat_meas))
            return

        self._pub_pose.publish(self._make_pose_stamped_quat(now, xyz, quat))
        # Gripper identical to the mapper's joint-path handling: rate-limit (DROID
        # parity) -> clip to [0,1] -> invert, so gripper behavior matches across modes.
        g_cmd = rate_limit_gripper(grip, robot_state["gripper_position"],
                                   self._cfg.gripper_max_delta)
        g_cmd = float(np.clip(g_cmd, 0.0, 1.0))
        width = 1.0 - g_cmd if self._cfg.gripper_invert else g_cmd
        self._pub_grip.publish(Float32(data=float(width)))

    def _make_pose_stamped_quat(self, now, xyz, quat_xyzw):
        """[x,y,z] + quaternion [x,y,z,w] (base frame) -> PoseStamped.

        The quaternion is used verbatim (no euler intermediate) -> the rotation the
        controller receives is exactly the rot6d/measured rotation, singularity-free.
        frame_id is the robot base ({ns}_link0, the frame o_t_ee arrives in). Python
        half of the interface contract with the cartesian_impedance_controller
        (PoseStamped on /{ns}/policy/target_pose, base frame, RT_QOS, control_hz)."""
        msg = PoseStamped()
        msg.header.stamp = now
        msg.header.frame_id = self._base_frame
        msg.pose.position.x = float(xyz[0])
        msg.pose.position.y = float(xyz[1])
        msg.pose.position.z = float(xyz[2])
        msg.pose.orientation.x = float(quat_xyzw[0])
        msg.pose.orientation.y = float(quat_xyzw[1])
        msg.pose.orientation.z = float(quat_xyzw[2])
        msg.pose.orientation.w = float(quat_xyzw[3])
        return msg

    def _publish_hold(self, now, joint_positions):
        """Republish `joint_positions` (measured q, or the last commanded target
        mid-episode -- see select_hold_target) as the control target -- the
        watchdog-safe 'stay put' / 'keep converging' command used on every
        non-action tick path."""
        hold = JointState()
        hold.header.stamp = now
        hold.position = joint_positions
        self._pub_control.publish(hold)

    def _record_tick(self, is_live, step_norm=None, cart_pos_err=None, cart_ori_err=None):
        """Accumulate one _tick_joint outcome (Change 2c); every _tick_log_every
        (~150, ~10s @15Hz) ticks, emit ONE throttled INFO line and reset the
        window -- except the ongoing HOLD streak, which spans windows so a long
        HOLD is still visible as it grows.

        cart_pos_err/cart_ori_err (LIVE ticks only) are the commanded Cartesian
        delta THIS tick -- ||pose7[:3] - measured pos|| and the wrap-safe euler
        rotation error norm, both from action_convert.compute_pose_err (the
        SAME pose error the IK consumes). Logged alongside step_norm so a large
        step_norm with SMALL cart err points at the IK amplifying a modest
        Cartesian command (H1), while a large cart err points at the policy
        itself commanding aggressive motion (H2). `saturation` is the fraction
        of LIVE ticks where either error already meets 90% of the per-step IK
        clamp (max_lin_delta / max_rot_delta) -- i.e. the mapper is about to
        clip this tick's motion regardless of which side is at fault.

        stale_cam_hold (HOLD ticks only) is a SUBSET of hold: it counts HOLD
        ticks whose most recent _build_observation call saw the image-staleness
        gate trip (self._stale_camera_active, set/cleared by _on_stale_cameras/
        _on_cameras_fresh on the inference-worker thread). Best-effort, not a
        tick-exact causal link (worker and tick run at different rates on
        different threads) -- but it separates "a dead camera is holding us"
        from "buffer underrun for some other reason" (slow network, cold
        start, ...) in post-run log analysis.
        """
        self._tick_count += 1
        if is_live:
            self._tick_live_count += 1
            self._tick_hold_streak = 0
            if step_norm is not None:
                self._tick_step_norms.append(step_norm)
            if cart_pos_err is not None and cart_ori_err is not None:
                self._tick_cart_pos_errs.append(cart_pos_err)
                self._tick_cart_ori_errs.append(cart_ori_err)
                if (cart_pos_err >= 0.9 * self._ik.max_lin_delta
                        or cart_ori_err >= 0.9 * self._ik.max_rot_delta):
                    self._tick_cart_sat_count += 1
        else:
            self._tick_hold_count += 1
            self._tick_hold_streak += 1
            self._tick_hold_streak_max = max(self._tick_hold_streak_max, self._tick_hold_streak)
            if self._stale_camera_active:
                self._tick_stale_hold_count += 1
        if self._tick_count < self._tick_log_every:
            return
        msg = (
            f"tick stats (n={self._tick_count}): live={self._tick_live_count} "
            f"hold={self._tick_hold_count} (stale_cam={self._tick_stale_hold_count}) "
            f"max_hold_streak={self._tick_hold_streak_max}"
        )
        if self._tick_step_norms:
            norms = np.asarray(self._tick_step_norms)
            msg += f" | step_norm mean={norms.mean():.4f} max={norms.max():.4f}"
        if self._tick_cart_pos_errs:
            pos_errs = np.asarray(self._tick_cart_pos_errs)
            ori_errs = np.asarray(self._tick_cart_ori_errs)
            sat_frac = self._tick_cart_sat_count / len(pos_errs)
            msg += (
                f" | cart_pos_err mean={pos_errs.mean():.4f} max={pos_errs.max():.4f} m"
                f" | cart_ori_err mean={ori_errs.mean():.4f} max={ori_errs.max():.4f} rad"
                f" | saturation={sat_frac:.2f}"
            )
        self.get_logger().info(msg)
        self._tick_count = 0
        self._tick_live_count = 0
        self._tick_hold_count = 0
        self._tick_stale_hold_count = 0
        self._tick_hold_streak_max = 0
        self._tick_step_norms.clear()
        self._tick_cart_pos_errs.clear()
        self._tick_cart_ori_errs.clear()
        self._tick_cart_sat_count = 0

    # ---- services / params ------------------------------------------------

    def _on_start(self, request, response):
        # Episode start: clear the server's temporal state and any stale chunk,
        # then engage. reset() may touch the network -> report failure cleanly.
        try:
            self._transport.reset()
        except Exception as exc:
            response.success = False
            response.message = f"transport.reset() failed: {exc}"
            return response
        # Bump the episode generation (under the lock the worker reads it with) so
        # any predict() in flight from a previous episode is discarded, then clear
        # and engage. Order matters: invalidate + clear BEFORE enabling.
        with self._lock:
            self._episode += 1
        self._buffer.clear()
        self._obs_wait_log_count = 0
        self._push_log_count = 0
        # Reset HOLD tracking so a stale target from the PREVIOUS episode can
        # never be replayed: until the first live action of this episode is
        # published, HOLD falls back to measured q (select_hold_target).
        self._last_cmd_q = None
        self._last_cmd_gripper = None
        self._enabled = True
        self.get_logger().info(f"policy started (task={self._task!r}).")
        response.success = True
        response.message = "policy started"
        return response

    def _on_stop(self, request, response):
        # Disengage: the tick HOLDs from the next step. Clear so a later start
        # never replays this episode's actions.
        self._enabled = False
        with self._lock:
            self._episode += 1
        self._buffer.clear()
        self.get_logger().info("policy stopped (holding measured q).")
        response.success = True
        response.message = "policy stopped (holding)"
        return response

    def _make_transport(self, endpoint):
        """Build a TransportClient for an endpoint. "fake" -> in-process echo stub
        (dry-run/bring-up/CI); anything else -> websocket+msgpack to a GPU server."""
        if endpoint == "fake":
            self.get_logger().warning("endpoint='fake' -> in-process FakeTransport (no GPU).")
            return FakeTransport()
        return WebsocketMsgpackClient(endpoint)

    def _set_endpoint(self, endpoint):
        """Re-point the transport at a different inference server at runtime (the UI
        infra-target switch). Disengages first so the tick HOLDs, invalidates any
        in-flight predict via the episode bump, swaps the transport, and closes the
        old one. Re-engage with start_policy to resume on the new server."""
        if endpoint == self._endpoint:
            return
        self._enabled = False
        with self._lock:
            self._episode += 1
        old = self._transport
        self._transport = self._make_transport(endpoint)
        self._endpoint = endpoint
        self._buffer.clear()
        try:
            old.close()
        except Exception:
            pass
        self.get_logger().info(f"inference endpoint -> {endpoint!r} (disengaged; start_policy to resume).")

    def _on_set_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == "task":
                self._task = p.value
                self.get_logger().info(f"task updated -> {self._task!r}")
            elif p.name == "endpoint":
                try:
                    self._set_endpoint(os.path.expandvars(str(p.value)))
                except Exception as exc:
                    self.get_logger().warning(f"set endpoint failed: {exc}")
                    return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    def shutdown(self):
        self._stop_event.set()
        if self._worker.is_alive():
            self._worker.join(timeout=1.0)
        try:
            self._transport.close()
        except Exception:
            pass


def main():
    rclpy.init()
    node = PolicyInferenceNode()

    # GC tuning for a steady control loop (identical to franka-vr): freeze
    # everything allocated during construction (moves it out of every future GC
    # scan) and disable the cyclic collector so a generational sweep can't inject
    # a multi-ms pause mid-tick (a late tick -> the 1 kHz follower holds a stale
    # target -> visible jerk). Per-tick numpy/message temporaries are freed by
    # refcounting, not the cyclic GC, so disabling is safe; re-enable if RSS grows.
    gc.collect()
    gc.freeze()
    gc.disable()

    # MultiThreadedExecutor so the timer (control tick) and the state/gripper/image
    # callbacks run concurrently in their separate callback groups (the inference
    # worker has its own dedicated thread).
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.shutdown()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
