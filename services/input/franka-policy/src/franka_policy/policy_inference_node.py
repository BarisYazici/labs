import gc
import os

# IDLE-CPU FIX (OpenBLAS spin-wait): numpy/scipy here link against OpenBLAS,
# whose worker-thread pool busy-SPINS (does not sleep) between calls for a
# fixed timeout. This node calls small-matrix BLAS/LAPACK at ~1 kHz -- every
# robot_state message runs FK + pose conversions (see _on_state), far faster
# than the spin timeout -- so the pool never idles and its threads burn ~1 core
# EACH (native threads that hold no Python state, invisible to py-spy),
# REGARDLESS of whether inference is engaged. Every matrix this node touches is
# tiny (<=7 DOF / 4x4), for which multi-threaded BLAS is pure overhead --
# single-threaded is equal-or-FASTER, so this cannot slow the observation/IK/
# publish path or change any numerical result (identical BLAS routines, one
# thread). Must be set BEFORE numpy/scipy import so OpenBLAS reads it at
# threadpool init; setdefault so an explicit external OPENBLAS_NUM_THREADS/
# OMP_NUM_THREADS override still wins. This changes NOTHING about the control
# contract: the 15 Hz HOLD tick, watchdog, and the no-endpoint fail-closed
# behavior are all untouched.
for _blas_env in (
    "OPENBLAS_NUM_THREADS",   # numpy.libs + scipy.libs OpenBLAS
    "OMP_NUM_THREADS",        # OpenMP-threaded builds
    "MKL_NUM_THREADS",        # MKL (if ever swapped in)
    "NUMEXPR_NUM_THREADS",
    "VECLIB_MAXIMUM_THREADS",
):
    os.environ.setdefault(_blas_env, "1")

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
from franka_policy.obs_builder import (
    ObservationActionGate,
    adapt_observation,
    encode_jpegs,
    stale_roles,
)
from franka_policy.action_convert import (
    adapt_action_to_wrist_target,
    action_to_q_target,
    compute_pose_err,
    euler_to_quat_xyzw,
    matrix_to_quat_xyzw,
    rate_limit_gripper,
    select_hold_target,
)
from franka_policy.transport import Observation, WebsocketMsgpackClient, FakeTransport
from robotiq_conventions import closed01_to_width_percent, knuckle_rad_to_closed01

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


def validate_action_chunk(actions, action_dim):
    """Validate untrusted model output against the selected node contract."""
    chunk = np.ascontiguousarray(np.asarray(actions, dtype=np.float32))
    if chunk.ndim != 2:
        raise ValueError(
            f"action chunk must be 2D (N, {action_dim}), got shape {chunk.shape}"
        )
    if chunk.shape[1] != int(action_dim):
        raise ValueError(
            f"action chunk width must be {action_dim}, got shape {chunk.shape}"
        )
    if chunk.shape[0] == 0:
        raise ValueError("action chunk must contain at least one action")
    if not np.all(np.isfinite(chunk)):
        raise ValueError("action chunk contains non-finite values")
    return chunk


class PolicyInferenceNode(Node):
    def __init__(self):
        super().__init__("franka_policy")
        # Params mirror config_policy.yml (design §8); declared with the same
        # defaults so the node is runnable without a YAML for bring-up/dry-run.
        self.declare_parameter("namespace", "fr3")
        self.declare_parameter("control_hz", 15.0)
        self.declare_parameter("endpoint", "")
        self.declare_parameter("task", "")
        self.declare_parameter("cadence", "per_step")       # "per_step" (default) | "chunked_async"
        self.declare_parameter("refill_threshold", 0.5)
        self.declare_parameter("jpeg_quality", 90)
        self.declare_parameter("image_size", [480, 640])    # [H, W] (ALOHA spec)
        self.declare_parameter("gripper_invert", True)
        # Per-tick gripper-delta clamp (DROID max_gripper_delta parity); rate-limits
        # the commanded gripper to ±this of the measured position. See PolicyConfig.
        self.declare_parameter("gripper_max_delta", 0.25)
        # Output interface: "joint_target" (IK -> joint targets, default) |
        # "cartesian_pose" (skip IK, publish PoseStamped on policy/target_pose).
        self.declare_parameter("output_mode", "joint_target")
        # Image-staleness gate (frozen-frame incident 2026-07-03): max age
        # (seconds) of the youngest required camera frame before
        # _build_observation holds instead of feeding a frozen frame to the
        # policy alongside live proprio. <= 0 disables. See PolicyConfig.
        self.declare_parameter("max_image_age_s", 0.5)
        self.declare_parameter("max_state_age_s", 0.5)
        self.declare_parameter("max_gripper_age_s", 0.5)
        self.declare_parameter("profile", "droid_ft5")
        self.declare_parameter(
            "arm_source_topic", "/fr3/source/policy/joint_states"
        )
        self.declare_parameter(
            "gripper_source_topic",
            "/fr3/source/policy/gripper/gripper_client/"
            "target_gripper_width_percent",
        )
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
            max_image_age_s=float(self.get_parameter("max_image_age_s").value),
            max_state_age_s=float(self.get_parameter("max_state_age_s").value),
            max_gripper_age_s=float(self.get_parameter("max_gripper_age_s").value),
            profile=self.get_parameter("profile").value,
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
        # One websocket connection has one receive stream. Serialize every
        # metadata/reset/predict/swap/close operation so replies cannot be
        # consumed by the wrong caller and a handshake applies to one transport.
        self._transport_lock = threading.RLock()
        self._transition_lock = threading.RLock()
        self._endpoint = self._cfg.endpoint
        self._transport = self._make_transport(self._endpoint)
        self.get_logger().info(f"inference endpoint: {self._endpoint!r}")

        # chunked_async re-infers below refill_threshold; per_step uses threshold
        # 1.0 so any consumed action triggers a re-infer (same code path, §6).
        self._refill_threshold = 1.0 if self._cfg.cadence == "per_step" else self._cfg.refill_threshold
        # Buffer width follows the selected contract's action width.
        self._buffer = ChunkBuffer(action_dim=self._cfg.action_dim)
        self._observation_gate = ObservationActionGate(self._buffer)

        self._lock = threading.Lock()
        # Final publication barrier. Every control-state/observation transition
        # advances this generation; popped actions carry a snapshot and must
        # revalidate it while holding this lock immediately before publication.
        self._publication_lock = threading.RLock()
        self._publication_generation = 0
        self._cart = np.zeros(6)         # FK(q)@POLICY_EE_SITE
        self._cart_meas = np.zeros(6)    # measured O_T_EE
        self._wrench = np.zeros(6)       # k_f_ext_hat_k: external wrench, stiffness frame
        self._q = np.zeros(7)
        self._dq = np.zeros(7)
        self._safe_q = None
        self._safe_wrist_pose = None  # [xyz(3), quat_xyzw(4)] at wrist_tcp_site
        self._gripper_knuckle_rad = 0.0  # raw follower gripper feedback
        self._have_state = False
        self._have_gripper = False
        self._state_ts = None
        self._gripper_ts = None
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
        self._stale_feedback_active = set()
        self._rate_limit_log_times = {}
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

        # Joint and gripper commands are source-only. The control-source mux is
        # the sole publisher to both hardware follower topics.
        self._pub_control = self.create_publisher(
            JointState, self.get_parameter("arm_source_topic").value, RT_QOS
        )
        self._pub_grip = self.create_publisher(
            Float32, self.get_parameter("gripper_source_topic").value, 10
        )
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
        try:
            position = list(msg.measured_joint_state.position)
            velocity = list(msg.measured_joint_state.velocity)
            p = msg.o_t_ee.pose.position
            o = msg.o_t_ee.pose.orientation
            w = msg.k_f_ext_hat_k.wrench
            q = np.asarray(position, dtype=float)
            dq = np.asarray(velocity, dtype=float)
            ee_position = np.asarray([p.x, p.y, p.z], dtype=float)
            ee_quat = np.asarray([o.x, o.y, o.z, o.w], dtype=float)
            wrench = np.asarray(
                [w.force.x, w.force.y, w.force.z,
                 w.torque.x, w.torque.y, w.torque.z],
                dtype=float,
            )
        except Exception as exc:
            self._reject_state_feedback(f"malformed robot state: {exc}")
            return
        if (
            q.shape != (7,)
            or dq.shape != (7,)
            or ee_position.shape != (3,)
            or ee_quat.shape != (4,)
            or wrench.shape != (6,)
            or not np.all(np.isfinite(q))
            or not np.all(np.isfinite(dq))
            or not np.all(np.isfinite(ee_position))
            or not np.all(np.isfinite(ee_quat))
            or not np.all(np.isfinite(wrench))
        ):
            self._reject_state_feedback(
                "malformed/non-finite robot state feedback"
            )
            return
        # ★ FRAME FIX (root cause of the wrist spin + no-descent): build the state
        # cartesian_position from the wrist_tcp_site FK of the MEASURED JOINTS --
        # POLICY_EE_SITE, the polymetis panda_hand_tcp frame the DROID policy was
        # TRAINED in -- NOT the measured O_T_EE (labs' flange/wrist_site) and not
        # the flange either. Feeding a mismatched frame makes the policy's state
        # disagree with training, which spun the wrist and blocked the descent.
        # DROID builds cartesian from FK(q) too, so this matches training.
        # (self._fk has its own mujoco model, pinned to the same POLICY_EE_SITE.)
        try:
            fk_pos, fk_euler = self._fk.forward_kinematics(q)
            cart = np.concatenate(
                [np.asarray(fk_pos, float), normalize_euler(fk_euler)]
            )
        # The MEASURED O_T_EE pose, as the broadcaster reports it. This is the
        # `cartesian_position` the fr3_station datasets recorded, and it is NOT
        # the same frame as the FK above. Task 3 derives their rigid transform
        # from every golden frame and applies it on the action path.
            cart_meas = pose_to_xyz_euler(ee_position, ee_quat)
        except Exception as exc:
            self._reject_state_feedback(f"robot pose conversion failed: {exc}")
            return
        # External wrench on the stiffness frame -- already in this message, so
        # it needs no extra subscription and shares the existing state freshness.
        if (
            np.asarray(cart).shape != (6,)
            or np.asarray(cart_meas).shape != (6,)
            or not np.all(np.isfinite(cart))
            or not np.all(np.isfinite(cart_meas))
        ):
            self._reject_state_feedback("non-finite converted robot pose")
            return
        try:
            safe_wrist_pose = np.concatenate(
                [np.asarray(cart[:3], dtype=float), euler_to_quat_xyzw(cart[3:])]
            )
        except Exception as exc:
            self._reject_state_feedback(f"wrist pose conversion failed: {exc}")
            return
        if safe_wrist_pose.shape != (7,) or not np.all(np.isfinite(safe_wrist_pose)):
            self._reject_state_feedback("non-finite converted wrist pose")
            return
        now = time.monotonic()
        with self._lock:
            self._cart = cart
            self._cart_meas = cart_meas
            self._wrench = wrench
            self._q = q
            self._dq = dq
            self._safe_q = q.copy()
            self._safe_wrist_pose = safe_wrist_pose.copy()
            self._have_state = True
            self._state_ts = now

    def _on_gripper(self, msg: JointState):
        try:
            valid = len(msg.position) >= 1 and bool(np.isfinite(msg.position[0]))
        except Exception:
            valid = False
        if not valid:
            with self._lock:
                self._have_gripper = False
                self._gripper_ts = None
            self._invalidate_observation()
            return
        with self._lock:
            self._gripper_knuckle_rad = float(msg.position[0])
            self._have_gripper = True
            self._gripper_ts = time.monotonic()

    def _make_image_cb(self, role):
        def _cb(msg: Image):
            # IDLE FAST-DROP (idle-CPU fix): while the policy is disengaged the
            # inference worker never reads self._images -- it early-returns on
            # `not self._enabled` (see _inference_loop) and builds no
            # observation. Decoding+copying every frame here would then be pure
            # waste: 3 ZED streams at ~29 Hz of 1280x720 bgra8 make the
            # np.ascontiguousarray full-frame copy below (~2.76 MB each, ~88
            # frames/s) the node's single largest CPU cost when nothing is
            # running (profiled at ~58% of samples / ~0.5 core idle). Drop the
            # frame at the callback boundary BEFORE any reshape/reorder/copy or
            # lock. `_enabled` is a plain bool read GIL-atomically -- the same
            # lock-free pattern this node already uses for it in _inference_loop
            # and _on_tick. This changes ONLY the disengaged path: when engaged
            # the body below runs byte-identically to before, so the LIVE
            # inference data path (and the 15 Hz HOLD tick, watchdog, and
            # no-endpoint fail-closed behavior, none of which touch _images) is
            # unchanged. On engage, callbacks resume converting immediately and
            # self._images repopulates within one frame period (~34 ms); until
            # all three roles are present AND fresh, the existing completeness +
            # staleness gates in _build_observation HOLD, exactly as they
            # already do at cold start.
            if not self._enabled:
                return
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
        build_epoch = self._observation_gate.snapshot_epoch()
        with self._lock:
            incomplete = (
                not self._have_state
                or not self._have_gripper
                or len(self._images) < len(self._cfg.camera_topics)
            )
            if incomplete:
                cart = cart_meas = images = image_ts = task = None
                gripper_knuckle_rad = None
            else:
                cart = self._cart.copy()
                cart_meas = self._cart_meas.copy()
                gripper_knuckle_rad = self._gripper_knuckle_rad
                state_ts = self._state_ts
                gripper_ts = self._gripper_ts
                images = dict(self._images)   # shallow copy of role->ndarray refs
                image_ts = dict(self._image_ts)
                task = self._task
        if incomplete:
            self._invalidate_observation()
            return None
        now = time.monotonic()
        stale_feedback = []
        if state_ts is None or now - state_ts > self._cfg.max_state_age_s:
            stale_feedback.append(("robot state", state_ts, self._cfg.max_state_age_s))
        if gripper_ts is None or now - gripper_ts > self._cfg.max_gripper_age_s:
            stale_feedback.append(
                ("gripper", gripper_ts, self._cfg.max_gripper_age_s)
            )
        if stale_feedback:
            self._invalidate_observation()
            self._on_stale_feedback(stale_feedback, now)
            return None
        self._on_feedback_fresh()
        # Image-staleness gate (frozen-frame incident 2026-07-03, root cause: a
        # dead ZED silently kept its LAST frame in self._images with no freshness
        # check, so the policy ran on frozen pixels + live proprio for ~90 min).
        # Ages are computed against the SAME clock (time.monotonic()) the image
        # callback stamped arrivals with -- see _make_image_cb. max_image_age_s
        # <= 0 disables the gate (stale_roles always returns []).
        ages = {role: now - ts for role, ts in image_ts.items()}
        stale = stale_roles(ages, self._cfg.max_image_age_s)
        if stale:
            self._invalidate_observation()
            self._on_stale_cameras(stale, ages)
            return None
        self._on_cameras_fresh()
        try:
            state = adapt_observation(
                self._cfg.contract, cart, cart_meas, gripper_knuckle_rad
            )
            jpegs = encode_jpegs(images, self._cfg.image_size, self._cfg.jpeg_quality)
        except Exception as exc:
            self._invalidate_observation()
            self.get_logger().warning(f"invalid observation feedback, holding: {exc}")
            return None
        if not self._observation_gate.mark_valid(build_epoch):
            return None
        return Observation(state=state, jpegs=jpegs, task=task)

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
                # frame in _build_observation, or a malformed chunk in push() must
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
                observation_epoch = self._observation_gate.snapshot_epoch()
                # Capture the episode generation BEFORE the (blocking) predict so a
                # result that lands after a stop/start boundary is discarded — never
                # push a chunk computed against the previous episode's scene + the
                # pre-reset() server temporal state into the freshly-cleared buffer.
                gen = self._episode
                t_rtt0 = time.perf_counter()
                actions, predict_ms = self._predict_with_transport(obs)
                # The transport codec is intentionally dimension-agnostic. This
                # node is the trust boundary that binds output to the explicitly
                # selected contract before ChunkBuffer can expose any row.
                actions = validate_action_chunk(
                    actions, self._cfg.contract.action_dim
                )
                rtt_ms = (time.perf_counter() - t_rtt0) * 1e3
                # last_predict_ms is an optional attribute (WebsocketMsgpackClient
                # stashes the server-reported compute time there; see transport/
                # base.py unpack_response_with_latency). Absent on FakeTransport /
                # older servers -> None, handled by _record_latency.
                self._record_latency(obs_ms, rtt_ms, predict_ms)
                with self._lock:
                    stale = (not self._enabled) or (gen != self._episode)
                if not stale and self._observation_gate.push_if_current(
                    observation_epoch, actions
                ):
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

    def _predict_with_transport(self, obs):
        """Run one predict on a snapshotted transport with single-receive ordering."""
        with self._transport_lock:
            transport = self._transport
            actions = transport.predict(obs)
            return actions, getattr(transport, "last_predict_ms", None)

    def _on_tick(self):
        now_mono = time.monotonic()
        with self._lock:
            safe_q = None if self._safe_q is None else self._safe_q.copy()
            safe_wrist_pose = (
                None
                if self._safe_wrist_pose is None
                else self._safe_wrist_pose.copy()
            )
            feedback_fresh = (
                self._have_state
                and self._have_gripper
                and self._state_ts is not None
                and self._gripper_ts is not None
                and now_mono - self._state_ts <= self._cfg.max_state_age_s
                and now_mono - self._gripper_ts <= self._cfg.max_gripper_age_s
            )
            if not feedback_fresh:
                robot_state = None
            else:
                robot_state = {
                    "cartesian_position": np.concatenate([self._cart[:3], self._cart[3:]]),
                    "joint_positions": self._q.copy(),
                    "joint_velocities": self._dq.copy(),
                    "measured_knuckle_rad": self._gripper_knuckle_rad,
                }
        now = self.get_clock().now().to_msg()
        if not feedback_fresh:
            self._invalidate_observation()
            if self._cfg.output_mode == "cartesian_pose":
                if safe_wrist_pose is None:
                    self._warn_rate_limited(
                        "no_safe_wrist_pose",
                        "no finite wrist_tcp_site pose has been received; "
                        "cannot publish a safe Cartesian HOLD",
                    )
                    return
                self._publish_cartesian_hold(now, safe_wrist_pose)
            else:
                if safe_q is None:
                    self._warn_rate_limited(
                        "no_safe_q",
                        "no finite robot state has been received; "
                        "cannot publish a safe joint HOLD",
                    )
                    return
                self._publish_hold(now, safe_q.tolist())
                self._record_tick(is_live=False)
            return
        # Consume the buffer once (None -> HOLD); both output modes pop identically,
        # only the realization differs (joint target vs Cartesian pose). Dispatch
        # on output_mode (design Bucket B): the default joint_target path is
        # unchanged; cartesian_pose skips the arm IK and publishes a PoseStamped.
        with self._publication_lock:
            publication_generation = self._publication_generation
            action, action_epoch, observation_valid = (
                self._observation_gate.pop_if_valid(self._enabled)
            )
        if self._cfg.output_mode == "cartesian_pose":
            self._tick_cartesian(
                now,
                robot_state,
                action,
                action_epoch,
                observation_valid,
                publication_generation,
            )
        else:
            self._tick_joint(
                now,
                robot_state,
                action,
                action_epoch,
                observation_valid,
                publication_generation,
            )

    def _tick_joint(
        self,
        now,
        robot_state,
        action,
        action_epoch,
        observation_valid,
        publication_generation=None,
    ):
        """Joint-target path: absolute Cartesian action ->
        bounded q_target via the reused mujoco IK + mapper, published as absolute
        joint targets to the joint_follower_controller."""
        hold_q = robot_state["joint_positions"].tolist()
        if action is None:
            # HOLD: buffer underrun OR policy stopped. Keep the policy source
            # fresh for mux handoff; the mux normally keeps the follower fed,
            # while the follower latches FAULT_HOLD if mux output becomes stale.
            # What we republish differs (DROID/polymetis parity,
            # select_hold_target): MID-EPISODE (policy engaged AND a live target
            # has already gone out this episode) we keep converging toward the
            # LAST COMMANDED target instead of snapping back to measured q, which
            # otherwise yanks the setpoint back to the lagging arm position and
            # stutters. Before the first live action, or once stopped, this is
            # exactly the legacy measured-q hold (self._last_cmd_q is None in
            # both cases -- reset on every start in _on_start / cleared on stop).
            self._publish_hold(
                now,
                select_hold_target(
                    self._enabled and observation_valid, self._last_cmd_q, hold_q
                ),
            )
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
            wrist_target, gripper_closed01 = adapt_action_to_wrist_target(
                self._cfg.contract, action
            )
            out = action_to_q_target(
                wrist_target,
                gripper_closed01,
                measured_knuckle_rad=robot_state["measured_knuckle_rad"],
                robot_state=robot_state,
                ik=self._ik,
                mapper=self._mapper,
                gripper_max_delta=self._cfg.gripper_max_delta,
                gripper_invert=self._cfg.gripper_invert,
            )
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
        # just fed the IK -- adapted target pose + compute_pose_err
        # against the measured cartesian_position. Not threaded out of
        # action_to_q_target to keep that function's signature unchanged.
        # Exception-isolated: must never affect the publish above.
        cart_pos_err = None
        cart_ori_err = None
        try:
            pose_err = compute_pose_err(
                robot_state["cartesian_position"], out["target_cartesian"]
            )
            cart_pos_err = float(np.linalg.norm(pose_err[:3]))
            cart_ori_err = float(np.linalg.norm(pose_err[3:6]))
        except Exception as exc:
            self.get_logger().warning(f"cartesian delta instrumentation failed: {exc}")

        def publish_live():
            js = JointState()
            js.header.stamp = now
            js.position = q_target.tolist()
            self._pub_control.publish(js)
            self._pub_grip.publish(Float32(data=float(out["gripper_width_pct"])))
            self._last_cmd_q = q_target.tolist()
            self._last_cmd_gripper = float(out["gripper_width_pct"])

        if publication_generation is None:
            with self._publication_lock:
                publication_generation = self._publication_generation
        if not self._run_if_action_current(
            publication_generation, action_epoch, action, publish_live
        ):
            self._publish_hold(now, hold_q)
            self._record_tick(is_live=False)
            return
        self._record_tick(is_live=True, step_norm=step_norm,
                          cart_pos_err=cart_pos_err, cart_ori_err=cart_ori_err)

    def _tick_cartesian(
        self,
        now,
        robot_state,
        action,
        action_epoch,
        observation_valid,
        publication_generation=None,
    ):
        """DROID-faithful path (output_mode=cartesian_pose): publish the wrist-TCP
        pose target (PoseStamped) for the C++ cartesian_impedance_controller and
        SKIP the arm IK. On underrun/stop/bad action: HOLD by publishing the
        current wrist_tcp_site FK pose so internal interpolation keeps the arm
        put and its watchdog stays fed (analogue of the joint path's measured-q HOLD).
        The gripper is unchanged from the joint path: rate-limited (A2) then
        clip[0,1] + gripper_invert, on the same Float32 width-percent topic.

        ROTATION STAYS IN SO(3): the target orientation is decoded rot6d -> matrix ->
        quaternion. HOLD reconstructs the current wrist-TCP FK orientation."""
        wrist_pose = np.asarray(
            robot_state["cartesian_position"], dtype=float
        ).reshape(6)
        xyz_meas = wrist_pose[:3]
        quat_meas = euler_to_quat_xyzw(wrist_pose[3:])
        if action is None:
            self._pub_pose.publish(self._make_pose_stamped_quat(now, xyz_meas, quat_meas))
            return
        # UNTRUSTED model output: a non-finite pose must never reach the controller.
        try:
            wrist_target, grip = adapt_action_to_wrist_target(
                self._cfg.contract, action
            )
            xyz = wrist_target[:3, 3]
            quat = matrix_to_quat_xyzw(wrist_target[:3, :3])
            if not (np.all(np.isfinite(xyz)) and np.all(np.isfinite(quat))):
                raise ValueError("non-finite pose from policy action")
        except Exception as exc:
            self.get_logger().warning(f"action->pose failed, holding: {exc}")
            self._pub_pose.publish(self._make_pose_stamped_quat(now, xyz_meas, quat_meas))
            return

        measured_closed01 = knuckle_rad_to_closed01(
            robot_state["measured_knuckle_rad"]
        )
        g_cmd = rate_limit_gripper(
            grip, measured_closed01, self._cfg.gripper_max_delta
        )
        g_cmd = float(np.clip(g_cmd, 0.0, 1.0))
        width = (
            closed01_to_width_percent(g_cmd)
            if self._cfg.gripper_invert
            else g_cmd
        )

        def publish_live():
            self._pub_pose.publish(self._make_pose_stamped_quat(now, xyz, quat))
            self._pub_grip.publish(Float32(data=float(width)))

        if publication_generation is None:
            with self._publication_lock:
                publication_generation = self._publication_generation
        if not self._run_if_action_current(
            publication_generation, action_epoch, action, publish_live
        ):
            self._pub_pose.publish(
                self._make_pose_stamped_quat(now, xyz_meas, quat_meas)
            )

    def _run_if_action_current(
        self, publication_generation, action_epoch, action, callback
    ):
        """Final action check, serialized against every invalidating transition."""
        with self._publication_lock:
            row = np.asarray(action)
            if (
                not self._enabled
                or publication_generation != self._publication_generation
                or row.shape != (self._cfg.contract.action_dim,)
                or not np.all(np.isfinite(row))
            ):
                return False
            return self._observation_gate.run_if_current(action_epoch, callback)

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

    def _publish_cartesian_hold(self, now, wrist_pose):
        """Publish a previously validated wrist_tcp_site pose as Cartesian HOLD."""
        pose = np.asarray(wrist_pose, dtype=float)
        if pose.shape != (7,) or not np.all(np.isfinite(pose)):
            self._warn_rate_limited(
                "invalid_safe_wrist_pose",
                "stored wrist_tcp_site HOLD pose is invalid; refusing publication",
            )
            return
        self._pub_pose.publish(
            self._make_pose_stamped_quat(now, pose[:3], pose[3:])
        )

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

    def _invalidate_observation(self):
        """Invalidate buffered/popped actions when observation feedback changes."""
        with self._publication_lock:
            self._publication_generation += 1
            self._observation_gate.invalidate()

    def _reject_state_feedback(self, reason):
        """Reject one robot-state sample without overwriting the last safe q."""
        with self._lock:
            self._have_state = False
            self._state_ts = None
        self._invalidate_observation()
        self._warn_rate_limited("invalid_state", f"{reason}; holding last finite q")

    def _warn_rate_limited(self, key, message, interval_s=1.0):
        now = time.monotonic()
        times = getattr(self, "_rate_limit_log_times", None)
        if times is None:
            self._rate_limit_log_times = {}
            times = self._rate_limit_log_times
        if now - times.get(key, float("-inf")) >= interval_s:
            self.get_logger().warning(message)
            times[key] = now

    def _on_stale_feedback(self, stale_feedback, now):
        names = {name for name, _timestamp, _limit in stale_feedback}
        self._stale_feedback_active.update(names)
        details = []
        for name, timestamp, limit in stale_feedback:
            age = float("inf") if timestamp is None else now - timestamp
            details.append(f"{name} age={age:.2f}s (limit {limit:.2f}s)")
        self._warn_rate_limited(
            "stale_feedback", "STALE FEEDBACK: " + ", ".join(details) + " -- holding"
        )

    def _on_feedback_fresh(self):
        if self._stale_feedback_active:
            self.get_logger().info("robot and gripper feedback fresh again")
            self._stale_feedback_active.clear()

    def _disengage_and_invalidate(self):
        """Enter HOLD and invalidate every in-flight, buffered, or popped action."""
        with self._publication_lock:
            self._enabled = False
            self._publication_generation += 1
            with self._lock:
                self._episode += 1
            self._observation_gate.invalidate()
            self._last_cmd_q = None
            self._last_cmd_gripper = None

    def _on_start(self, request, response):
        with self._transition_lock:
            return self._on_start_serialized(request, response)

    def _on_start_serialized(self, request, response):
        # Bind the configured semantic contract to the loaded checkpoint BEFORE
        # reset/predict. Shape alone is insufficient: both production contracts
        # are 10D but use different frames and gripper-state semantics.
        # Disengage before either blocking round-trip so the independent timer
        # publishes measured-q HOLD throughout the handshake.
        self._disengage_and_invalidate()
        with self._transport_lock:
            transport = self._transport
            try:
                metadata = transport.metadata()
                contract = self._cfg.contract
                mismatches = []
                if metadata.protocol_version != 1:
                    mismatches.append(
                        f"protocol_version server={metadata.protocol_version} node=1"
                    )
                if metadata.contract_name != contract.name:
                    mismatches.append(
                        f"contract_name server={metadata.contract_name!r} "
                        f"node={contract.name!r}"
                    )
                if metadata.state_dim != contract.state_dim:
                    mismatches.append(
                        f"state_dim server={metadata.state_dim} node={contract.state_dim}"
                    )
                if metadata.action_dim != contract.action_dim:
                    mismatches.append(
                        f"action_dim server={metadata.action_dim} node={contract.action_dim}"
                    )
                if mismatches:
                    return self._fail_start(
                        response,
                        "server metadata mismatch: " + "; ".join(mismatches),
                    )
                transport.reset()
            except Exception as exc:
                return self._fail_start(
                    response, f"metadata/reset handshake failed: {exc}"
                )
            # Still under the transport lock: the checked/reset instance is the
            # exact instance made eligible for prediction. Endpoint swap cannot
            # substitute a different transport until after this linearization.
            if transport is not self._transport:
                return self._fail_start(
                    response, "inference endpoint changed during handshake"
                )
            self._obs_wait_log_count = 0
            self._push_log_count = 0
            with self._publication_lock:
                self._publication_generation += 1
                self._enabled = True
        self.get_logger().info(f"policy started (task={self._task!r}).")
        response.success = True
        response.message = "policy started"
        return response

    def _fail_start(self, response, message):
        """Disengage atomically enough for the independent timer to HOLD."""
        self._disengage_and_invalidate()
        response.success = False
        response.message = message
        return response

    def _on_stop(self, request, response):
        with self._transition_lock:
            # Disengage: the tick HOLDs from the next step. Clear so a later start
            # never replays this episode's actions.
            self._disengage_and_invalidate()
            self.get_logger().info("policy stopped (holding measured q).")
            response.success = True
            response.message = "policy stopped (holding)"
            return response

    def _make_transport(self, endpoint):
        """Build a TransportClient for an endpoint. "fake" -> in-process echo stub
        (dry-run/bring-up/CI); anything else -> websocket+msgpack to a GPU server."""
        if endpoint == "fake":
            self.get_logger().warning(
                "endpoint='fake' enables action-producing FakeTransport; "
                "development/tests only, never production or no-hardware-safe"
            )
            return FakeTransport(
                contract_name=self._cfg.contract.name,
                state_dim=self._cfg.contract.state_dim,
                action_dim=self._cfg.contract.action_dim,
            )
        if not endpoint or "$" in endpoint:
            # Keep the source node alive and publishing HOLD while no GPU target
            # is configured. The operator API sets a concrete endpoint before
            # start_policy, where metadata validation still fails closed.
            self.get_logger().warning(
                "inference endpoint is not configured; policy remains stopped "
                "until the operator selects a valid target"
            )
        return WebsocketMsgpackClient(endpoint)

    def _set_endpoint(self, endpoint):
        """Re-point the transport at a different inference server at runtime (the UI
        infra-target switch). Disengages first so the tick HOLDs, invalidates any
        in-flight predict via the episode bump, swaps the transport, and closes the
        old one. Re-engage with start_policy to resume on the new server."""
        with self._transition_lock:
            if endpoint == self._endpoint:
                return
            with self._transport_lock:
                self._disengage_and_invalidate()
                old = self._transport
                replacement = self._make_transport(endpoint)
                self._transport = replacement
                self._endpoint = endpoint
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
        with self._transport_lock:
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
