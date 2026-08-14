import gc
import os

# IDLE-CPU FIX (OpenBLAS spin-wait): numpy/scipy here link against OpenBLAS,
# whose worker-thread pool busy-SPINS (does not sleep) between calls for a
# fixed timeout. This node calls small-matrix BLAS/LAPACK at ~1 kHz -- every
# robot_state message runs pose_to_xyz_euler -> scipy Rotation.from_quat/
# as_euler (see _on_state), far faster than the spin timeout -- so the pool
# never idles and its threads burn ~1 core EACH (profiled: 3 native threads at
# ~95% = ~285%, invisible to py-spy as they hold no Python state), REGARDLESS of
# whether teleop is engaged. Every matrix this node touches is tiny (<=7 DOF /
# 4x4), for which multi-threaded BLAS is pure overhead -- single-threaded is
# equal-or-FASTER, so this cannot slow the pose->IK->publish path or change any
# numerical result (identical BLAS routines, one thread). Must be set BEFORE
# numpy/scipy import so OpenBLAS reads it at threadpool init; setdefault so an
# explicit external OPENBLAS_NUM_THREADS/OMP_NUM_THREADS override still wins.
# This changes NOTHING about the control contract: tick rate, engage/disengage,
# HOLD, watchdog, and QoS are all untouched.
for _blas_env in (
    "OPENBLAS_NUM_THREADS",   # numpy.libs + scipy.libs OpenBLAS
    "OMP_NUM_THREADS",        # OpenMP-threaded builds
    "MKL_NUM_THREADS",        # MKL (if ever swapped in)
    "NUMEXPR_NUM_THREADS",
    "VECLIB_MAXIMUM_THREADS",
):
    os.environ.setdefault(_blas_env, "1")

import subprocess
import threading
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String
from geometry_msgs.msg import PoseStamped, TwistStamped
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from franka_msgs.msg import FrankaRobotState
from oculus_reader.reader import OculusReader

from droid.controllers.oculus_controller import VRPolicy
from franka_vr.webxr_pose_source import (
    WebXRPoseSource,
    resolve_max_pose_age_s,
    select_pose_source,
)
from franka_vr.webxr_server import resolve_pose_port, start_pose_server
from franka_ik import QPIKSolver, TeleopMapper, pose_to_xyz_euler, xyz_euler_to_pos_quat
from franka_vr.arm_pipeline import (
    ArmPipelineConfig,
    apply_base_rotation,
    base_rotation_matrix,
    f_t_ee_cross_arm_warning,
    f_t_ee_warning,
    legacy_arm_config,
    resolve_rmat_reorder,
    rotate_pose_from_nominal,
    rotate_pose_to_nominal,
    tick_all_arms,
)
from franka_vr.ui_events import QuestUIEventRepeater
from franka_vr.base_twist import BaseTwistMapper, gate_open, worst_stick_age_s
from franka_vr.lift_jog import (
    DEFAULT_GOAL_TIMEOUT_S,
    LiftJogController,
    LiftJogDriver,
    LiftJogWorker,
)

# RT-appropriate QoS for the streaming control + state loop: a late/duplicate
# joint sample is worse than a dropped one, so BEST_EFFORT (no retransmit /
# head-of-line blocking) + KEEP_LAST depth 1 (latest only) + VOLATILE (never
# replay stale targets to a late joiner — dangerous for a robot). This is the
# RT-correct profile; the previous bare-int `10` meant RELIABLE/KEEP_LAST(10),
# which buffers stale samples and adds jitter on a 1 kHz-fed control path.
RT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.VOLATILE,
)

#  Base command stream. NOT on the 1 kHz arm-target path, and the zero twist on
#  disengage must not be the packet that gets dropped -> RELIABLE. Still depth 1 +
#  VOLATILE: only the newest command matters.
BASE_CMD_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.VOLATILE,
)
#  controller_coordinator ~/state is latched (transient_local) at 10 Hz.
#  BECAUSE it is latched, a dead coordinator's last message stays readable forever --
#  which is exactly why gate_open() ages entries out (see base_twist.GATE_MAX_AGE_S).
GATE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


#  Dry-run axis logging period. ~2 Hz: fast enough to watch a hand move, slow enough
#  that it does not bury every other line in the log.
DRY_RUN_LOG_PERIOD_S = 0.5


def disable_quest_proximity(logger=None):
    """Stop the Quest pausing the teleop app when the headset isn't being worn.

    Our teleop app is immersive (vr_only). The Quest pauses the foreground VR
    app the instant the proximity sensor reads "not worn", which cuts the
    controller pose stream -> the franka_follower watchdog then sees a stale
    target. These two adb broadcasts disable that automation and pin the sensor
    to "worn", so the headset can sit on a stand facing the workspace without
    the stream dying. Device-level + best-effort; they reset only when the
    *Quest itself* reboots, so we (re-)send them once per run. Safe no-op if adb
    is absent/unauthorized. Transport-aware: targets the Wi-Fi device when
    OCULUS_READER_IP is set, else the default (USB) device. Mirrors
    droid's disable_quest_proximity().
    """
    oculus_ip = os.environ.get("OCULUS_READER_IP")
    target = ["-s", f"{oculus_ip}:5555"] if oculus_ip else []
    for action in ("automation_disable", "prox_close"):
        try:
            subprocess.run(
                ["adb", *target, "shell", "am", "broadcast", "-a",
                 f"com.oculus.vrpowermanager.{action}"],
                check=False, capture_output=True, timeout=10,
            )
        except Exception as exc:  # adb missing/unauthorized -> degrade, don't crash teleop
            if logger is not None:
                logger.warning(f"Quest proximity broadcast '{action}' failed: {exc}")
    if logger is not None:
        logger.info("Quest proximity automation disabled (headset can be doffed without losing tracking).")


def _make_oculus_reader(logger=None):
    """The process's single pose source: the Quest APK over adb, or a WebXR browser.

    Defaults to the APK so existing deployments are unchanged. The WebXR path exists
    because the Quest runs one immersive app at a time, so the APK cannot coexist with
    a stereo video view.

    `logger` is the node's ROS logger. It is threaded all the way into the source and
    the socket server so the WebXR path is visible in `ros2 log` like everything else:
    which source was selected, whether it is a dry run, and any bind failure on the
    server thread -- which otherwise left the node running with a source that could
    never receive a frame.
    """

    def _log(message):
        if logger is None:
            print(f"[franka_vr] {message}")
        else:
            logger.info(message)

    def _apk():
        _log("pose source: apk (Quest teleop APK over adb)")
        ip = os.environ.get("OCULUS_READER_IP") or None
        if ip:
            print(f"[franka_vr] Quest transport: Wi-Fi adb @ {ip}:5555")
            return OculusReader(ip_address=ip)
        return OculusReader()

    def _webxr():
        dry_run = str(os.environ.get("VR_DRY_RUN", "")).strip().lower() in {"1", "true", "yes"}
        #  Both resolvers raise a message naming the variable rather than a bare
        #  int()/float() traceback. VR_POSE_MAX_AGE_S is also range-checked: it is this
        #  branch's only new safety mechanism, so a typo must not disable it silently.
        max_pose_age_s = resolve_max_pose_age_s(os.environ.get("VR_POSE_MAX_AGE_S"))
        port = resolve_pose_port(os.environ.get("VR_POSE_PORT"))
        _log(
            f"pose source: webxr (dry_run={dry_run}, port={port}, "
            f"max_pose_age_s={max_pose_age_s:.3f})"
        )
        source = WebXRPoseSource(
            max_pose_age_s=max_pose_age_s,
            dry_run=dry_run,
            logger=logger,
        )
        start_pose_server(source, port=port, logger=logger)
        return source

    return select_pose_source(os.environ, _apk, _webxr)


class _ArmPipeline:
    """One arm: VRPolicy -> TeleopMapper/QP-IK -> that arm's source topics.

    Holds its own state buffer and lock so two arms never serialise on each other.
    """

    def __init__(self, node, cfg, oculus_reader):
        self.cfg = cfg
        self.vr = VRPolicy(
            right_controller=cfg.right_controller,
            stock_mapping=cfg.stock_mapping,
            rmat_reorder=list(cfg.rmat_reorder),
            pos_action_gain=cfg.pos_action_gain,
            rot_action_gain=cfg.rot_action_gain,
            gripper_action_gain=cfg.gripper_action_gain,
            oculus_reader=oculus_reader,
            spatial_rotation=cfg.spatial_rotation,
        )
        #  Mount correction, BOTH directions. R takes this arm's base frame into the
        #  nominal frame N (the platform base_link that rmat_reorder maps the headset
        #  into); R^T takes N back into the arm. Both are None when the rotation is the
        #  identity, so the single-arm path does zero extra work and cannot drift.
        rot = base_rotation_matrix(cfg.base_rotation_rpy)
        identity = np.allclose(rot, np.eye(3), atol=1e-12)
        self.rot = None if identity else rot
        self.rot_t = None if identity else rot.T
        #  One solver + mapper per arm: QPIKSolver carries mutable MuJoCo state
        #  (mjModel/mjData), so sharing one instance across arms would interleave
        #  two arms' qpos into a single solve.
        self.mapper = TeleopMapper(
            QPIKSolver(), control_hz=int(node._hz), gripper_invert=cfg.gripper_invert
        )
        self.lock = threading.Lock()
        self.cart = np.zeros(6)
        self.q = np.zeros(7)
        self.dq = np.zeros(7)
        self.gripper_pct = 0.0
        self.have_state = False
        #  This arm's Desk flange->EE transform as reported by the robot, and the last
        #  value already logged. Cached as a plain tuple so the check on the tick thread
        #  is a comparison, not a transform: it is static while the robot is up.
        self.f_t_ee = None
        self.f_t_ee_seen = None

        self.pub_control = node.create_publisher(JointState, cfg.source_topic, RT_QOS)
        self.pub_engaged = node.create_publisher(Bool, cfg.engaged_topic, RT_QOS)
        self.pub_action = node.create_publisher(JointState, cfg.action_topic, 10)
        self.pub_cart_action = node.create_publisher(PoseStamped, cfg.cartesian_topic, 10)
        self.pub_grip = node.create_publisher(Float32, cfg.gripper_topic, 10)

        node.create_subscription(
            FrankaRobotState, cfg.robot_state_topic, self._on_state,
            RT_QOS, callback_group=node._io_cbg,
        )
        node.create_subscription(
            JointState, cfg.gripper_state_topic, self._on_gripper,
            RT_QOS, callback_group=node._io_cbg,
        )

    def _on_state(self, msg):
        p = msg.o_t_ee.pose.position
        o = msg.o_t_ee.pose.orientation
        # Converted OUTSIDE the lock: scipy work must not block the tick thread.
        cart = pose_to_xyz_euler([p.x, p.y, p.z], [o.x, o.y, o.z, o.w])
        q = np.array(msg.measured_joint_state.position[:7], dtype=float)
        dq = np.array(msg.measured_joint_state.velocity[:7], dtype=float)
        #  Carried through because O_T_EE above is measured at flange * F_T_EE while the
        #  IK controls the flange; VRTeleopNode._check_end_effector_frames turns a
        #  non-identity value into a log line instead of a mystery in the tracking feel.
        f = msg.f_t_ee.pose
        f_t_ee = (
            f.position.x, f.position.y, f.position.z,
            f.orientation.x, f.orientation.y, f.orientation.z, f.orientation.w,
        )
        with self.lock:
            self.cart = cart
            self.q = q
            self.dq = dq
            self.f_t_ee = f_t_ee
            self.have_state = True

    def _on_gripper(self, msg):
        if msg.position:
            with self.lock:
                self.gripper_pct = float(msg.position[0])

    def tick(self, node):
        """One 15 Hz step for this arm. Returns the VRPolicy info dict."""
        vr_info = self.vr.get_info()
        movement_enabled = bool(vr_info["movement_enabled"])
        self.pub_engaged.publish(Bool(data=movement_enabled))

        with self.lock:
            if not self.have_state:
                return vr_info
            robot_state = {
                "cartesian_position": np.concatenate([self.cart[:3], self.cart[3:]]),
                "joint_positions": self.q.copy(),
                "joint_velocities": self.dq.copy(),
                "gripper_position": self.gripper_pct,
            }

        stamp = node.get_clock().now().to_msg()
        js = JointState()
        js.header.stamp = stamp

        if not movement_enabled:
            # Disengaged: stream the measured pose as a HOLD target so the mux
            # always sees a fresh, valid source (ARCHITECTURE.md section 4.2).
            js.position = robot_state["joint_positions"].tolist()
            self.pub_control.publish(js)
            return vr_info

        # FRAMES, both halves of the mount correction:
        #   robot_state          -- ARM frame (cartesian_position is O_T_EE, i.e. in
        #                           <arm>_link0). What the IK and the follower need.
        #   vr_robot_state       -- NOMINAL frame N. VRPolicy's hand deltas are in N
        #                           (that is what rmat_reorder maps the headset into),
        #                           and it SUBTRACTS the robot's cartesian offset from
        #                           them, so the robot pose it is fed must be in N too.
        #                           Feeding the arm-frame pose mixes frames inside that
        #                           subtraction and the R^T below then over-rotates the
        #                           feedback term.
        # Joint positions/velocities and the gripper are frame-agnostic and shared.
        vr_robot_state = robot_state
        if self.rot is not None:
            vr_robot_state = dict(robot_state)
            vr_robot_state["cartesian_position"] = rotate_pose_to_nominal(
                robot_state["cartesian_position"], self.rot
            )
        action7, info = self.vr.forward({"robot_state": vr_robot_state}, include_info=True)
        if self.rot_t is not None:
            # Mount correction: nominal frame N -> this arm's base frame. Applied AFTER
            # VRPolicy's rmat_reorder remap and BEFORE the IK, which solves in the arm
            # frame. Paired with the pre-rotation above: with both deltas in N the
            # subtraction is coherent and steady state is R^T @ (hand delta) in arm
            # coordinates, which is what a rotated mount should track.
            action7 = apply_base_rotation(action7, self.rot_t)
        # The mapper gets the ARM-frame dict: it reads joint_positions and hands the
        # same dict to the QP-IK, which must keep solving in the arm frame.
        out = self.mapper.compute(action7, info, robot_state)

        js.position = out["q_target"].tolist()
        self.pub_control.publish(js)

        act = JointState()
        act.header.stamp = stamp
        # dq lives in .position on purpose -- dataset-builder reads only .position.
        act.position = out["dq_action"].tolist()
        self.pub_action.publish(act)

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.cfg.frame_id
        # out["target_cartesian"] is VRPolicy's info["target_cartesian_position"],
        # so it is in whatever frame VRPolicy was fed -- N when the mount is rotated.
        # header.frame_id is <arm>_link0, so bring it back to the ARM frame or the
        # recorded/published pose contradicts its own frame_id.
        target_cartesian = out["target_cartesian"]
        if self.rot is not None:
            target_cartesian = rotate_pose_from_nominal(target_cartesian, self.rot)
        pos, quat = xyz_euler_to_pos_quat(target_cartesian)
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
            float(pos[0]), float(pos[1]), float(pos[2])
        )
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = (
            float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
        )
        self.pub_cart_action.publish(pose)

        self.pub_grip.publish(Float32(data=float(out["gripper_width_pct"])))
        return vr_info


class VRTeleopNode(Node):
    def __init__(self):
        super().__init__("franka_vr")
        self.declare_parameter("namespace", "fr3")
        self.declare_parameter("control_hz", 15.0)
        self.declare_parameter("stock_mapping", True)  # DROID-dataset-faithful
        self.declare_parameter("gripper_invert", False)
        self.declare_parameter("arm_source_topic", "/fr3/source/vr/joint_states")
        self.declare_parameter("engaged_topic", "/fr3/source/vr/engaged")
        self.declare_parameter("ui_navigation_enabled", True)
        # --- TMR base (fr3_mobile_duo). Disabled by default: fr3_droid's
        # --- config_vr.yml sets none of these and must keep behaving identically.
        self.declare_parameter("base.enabled", False)
        self.declare_parameter("base.cmd_vel_topic", "/swerve_drive_controller/cmd_vel")
        self.declare_parameter("base.frame_id", "base_link")
        # [""] is the declarable empty default for a string array in rclpy; empty
        # entries are filtered out below. No gate topic => explicitly ungated
        # (phase-1 base-only bring-up, where no coordinator exists yet).
        self.declare_parameter(
            "base.gate_state_topics",
            [""],
            ParameterDescriptor(type=ParameterType.PARAMETER_STRING_ARRAY),
        )
        self.declare_parameter("base.deadzone", 0.3)
        self.declare_parameter("base.max_vx", 0.3)
        self.declare_parameter("base.max_vy", 0.3)
        self.declare_parameter("base.max_wz", 0.5)
        self.declare_parameter("base.accel_limit_linear", 0.5)
        self.declare_parameter("base.accel_limit_angular", 1.0)
        self.declare_parameter("base.input_timeout_s", 0.3)

        # --- spine lift (fr3_mobile_duo). Disabled by default. ---
        self.declare_parameter("lift.enabled", False)
        self.declare_parameter("lift.action_name", "/franka_spine_node/move_absolute")
        self.declare_parameter("lift.position_service", "/franka_spine_node/get_position")
        self.declare_parameter("lift.deadzone", 0.3)
        self.declare_parameter("lift.lookahead_m", 0.04)
        self.declare_parameter("lift.min_velocity", 0.005)
        self.declare_parameter("lift.max_velocity", 0.04)
        self.declare_parameter("lift.acceleration", 0.05)
        self.declare_parameter("lift.deceleration", 0.05)
        self.declare_parameter("lift.min_position_m", 0.0)
        self.declare_parameter("lift.max_position_m", 0.5)
        self.declare_parameter("lift.command_period_s", 0.2)
        self.declare_parameter("lift.position_poll_period_s", 0.5)
        # Same stale-stick budget as the base. Any hand's reader going stale halts the jog.
        self.declare_parameter("lift.input_timeout_s", 0.3)
        # Fail-open release for a goal the spine action server never answers. Every
        # call on this path is async, so without it a lost response would disable the
        # jog silently and permanently. See franka_vr.lift_jog.DEFAULT_GOAL_TIMEOUT_S
        # for the sizing (well above the longest legal goal, so it never fires in
        # normal jogging).
        self.declare_parameter("lift.goal_timeout_s", DEFAULT_GOAL_TIMEOUT_S)

        # Multi-arm form. Empty (the default) -> the legacy single-arm path, i.e.
        # exactly what fr3_droid's config_vr.yml produces.
        self.declare_parameter(
            "arms", [""], ParameterDescriptor(type=ParameterType.PARAMETER_STRING_ARRAY)
        )

        # A/B "save/discard" review events exist for the data-collection workflow.
        # fr3_droid keeps them (default True); fr3_mobile_duo has no recording
        # pipeline, so publishing them there would be dead traffic.
        self.declare_parameter("review_events_enabled", True)
        ns = self.get_parameter("namespace").value
        self._ns = ns
        self._hz = float(self.get_parameter("control_hz").value)
        self._ui_navigation_enabled = bool(
            self.get_parameter("ui_navigation_enabled").value
        )

        # Decouple state ingestion from the control tick: with a MultiThreadedExecutor
        # the timer (IK solve) and the state/gripper callbacks run on separate threads,
        # so the IK can't starve an arm's _on_state and a state burst can't delay the tick.
        self._tick_cbg = MutuallyExclusiveCallbackGroup()
        self._io_cbg = MutuallyExclusiveCallbackGroup()

        arm_keys = [k for k in self.get_parameter("arms").value if k]
        arm_configs = (
            [self._declare_arm(k) for k in arm_keys]
            if arm_keys
            else [
                legacy_arm_config(
                    namespace=self._ns,
                    arm_source_topic=str(self.get_parameter("arm_source_topic").value),
                    engaged_topic=str(self.get_parameter("engaged_topic").value),
                    stock_mapping=bool(self.get_parameter("stock_mapping").value),
                    gripper_invert=bool(self.get_parameter("gripper_invert").value),
                )
            ]
        )

        # ONE OculusReader for the whole process: the Quest is a single adb
        # logcat stream and two readers would fight over the device.
        #
        # ORDER MATTERS AND MUST MATCH PRODUCTION: what has to exist FIRST is the
        # underlying OculusReader / adb link itself (previously opened as a side
        # effect of constructing VRPolicy; now opened directly by
        # _make_oculus_reader()) -- only THEN can disable_quest_proximity(...) run.
        # ARCHITECTURE.md section 9.10 documents it as running "right after VRPolicy
        # opens the adb link", because the proximity setting is pushed over that
        # already-open adb connection. Disabling first would have no connection to
        # push through. Keep this order; inverting it is a silent behavioural
        # regression for fr3_droid.
        self._reader = _make_oculus_reader(self.get_logger())
        #  Positive check on the APK reader, not "not WebXR": the broadcasts only make
        #  sense for a Quest reached over adb, so a third source type must not inherit
        #  them by default.
        if isinstance(self._reader, OculusReader):
            disable_quest_proximity(self.get_logger())

        self._arms = [_ArmPipeline(self, cfg, self._reader) for cfg in arm_configs]
        #  Dry-run axis logging (see _log_dry_run). Only the WebXR source has a dry-run
        #  mode; the APK path is unaffected.
        self._dry_run_source = (
            self._reader if isinstance(self._reader, WebXRPoseSource) and self._reader.dry_run
            else None
        )
        self._dry_run_logged_at = 0.0
        # Base/lift/UI read the sticks through one policy. Prefer the right-hand
        # one so `success`/`failure` keep mapping to A/B as they do today.
        self._primary = next(
            (a for a in self._arms if a.cfg.right_controller), self._arms[0]
        )
        self.get_logger().info(
            "arm pipelines: %s"
            % ", ".join(f"{a.cfg.key}({a.cfg.vr_controller})" for a in self._arms)
        )
        self._pub_review = self.create_publisher(String, f"/{ns}/leader/vr/review_event", 10)
        self._pub_ui_event = self.create_publisher(String, f"/{ns}/leader/vr/ui_event", 10)
        self._ui_events = QuestUIEventRepeater()
        self._last_success_button = False
        self._last_failure_button = False
        self._review_events_enabled = bool(self.get_parameter("review_events_enabled").value)
        self._gate_lock = threading.Lock()
        self._base_gate_states = {}
        self._base = None
        if bool(self.get_parameter("base.enabled").value):
            self._base = BaseTwistMapper(
                deadzone=float(self.get_parameter("base.deadzone").value),
                max_vx=float(self.get_parameter("base.max_vx").value),
                max_vy=float(self.get_parameter("base.max_vy").value),
                max_wz=float(self.get_parameter("base.max_wz").value),
                accel_limit_linear=float(self.get_parameter("base.accel_limit_linear").value),
                accel_limit_angular=float(self.get_parameter("base.accel_limit_angular").value),
                input_timeout_s=float(self.get_parameter("base.input_timeout_s").value),
            )
            self._base_frame_id = str(self.get_parameter("base.frame_id").value)
            self._pub_base = self.create_publisher(
                TwistStamped,
                str(self.get_parameter("base.cmd_vel_topic").value),
                BASE_CMD_QOS,
            )
            gate_topics = [
                t for t in self.get_parameter("base.gate_state_topics").value if t
            ]
            for topic in gate_topics:
                # (state_string, monotonic receipt time). -inf => never received, which
                # gate_open() treats as closed.
                self._base_gate_states[topic] = ("UNKNOWN", float("-inf"))
                self.create_subscription(
                    String,
                    topic,
                    lambda msg, t=topic: self._on_gate_state(t, msg),
                    GATE_QOS,
                    callback_group=self._io_cbg,
                )
            self.get_logger().info(
                "base module enabled: cmd_vel=%s gate=%s"
                % (self.get_parameter("base.cmd_vel_topic").value, gate_topics or "NONE (ungated)")
            )

        self._lift = None
        self._lift_worker = None
        # ONE lock guards the whole lift lifecycle: the goal handle, the driver's
        # tracker state and the cached position. It is taken by the LIFT WORKER THREAD
        # (which runs the driver and therefore the two action calls) and by the io
        # thread's action callbacks. The 15 Hz tick thread NEVER takes it -- that is
        # the whole point of the worker; see franka_vr.lift_jog.LiftJogWorker.
        self._lift_lock = threading.Lock()
        self._lift_goal_handle = None
        # The ONE action call a lift step may produce, staged under _lift_lock by
        # _send_lift_goal / _cancel_lift_goal and issued by _run_lift_tick after the
        # lock is dropped. See _run_lift_tick for why it cannot be issued in place.
        self._lift_pending_call = None
        # Cached ActionClient.server_is_ready(). Refreshed on the io thread by
        # _poll_lift_position; see _send_lift_goal for why the tick thread must not
        # call it itself. Plain attribute: a bool store/load is atomic under the GIL.
        self._lift_server_ready = False
        if bool(self.get_parameter("lift.enabled").value):
            # franka_spine_msgs exists only in the jazzy-pin image. Import inside the
            # guard and stash BOTH types on self -- every later use goes through these
            # attributes, never a bare module-level name.
            from franka_spine_msgs.action import MoveAbsolute
            from franka_spine_msgs.srv import GetPosition
            self._MoveAbsolute = MoveAbsolute
            self._GetPosition = GetPosition
            self._lift = LiftJogController(
                deadzone=float(self.get_parameter("lift.deadzone").value),
                lookahead_m=float(self.get_parameter("lift.lookahead_m").value),
                min_velocity=float(self.get_parameter("lift.min_velocity").value),
                max_velocity=float(self.get_parameter("lift.max_velocity").value),
                min_position_m=float(self.get_parameter("lift.min_position_m").value),
                max_position_m=float(self.get_parameter("lift.max_position_m").value),
                command_period_s=float(self.get_parameter("lift.command_period_s").value),
            )
            # Read ONCE here, like every other lift parameter: _tick_lift runs 15x a
            # second and Node.get_parameter takes the node parameter lock and builds a
            # Parameter object on every call.
            self._lift_input_timeout_s = float(
                self.get_parameter("lift.input_timeout_s").value
            )
            self._lift_driver = LiftJogDriver(
                self._lift,
                self._send_lift_goal,
                self._cancel_lift_goal,
                goal_timeout_s=float(self.get_parameter("lift.goal_timeout_s").value),
            )
            self._lift_accel = float(self.get_parameter("lift.acceleration").value)
            self._lift_decel = float(self.get_parameter("lift.deceleration").value)
            self._lift_action = ActionClient(
                self,
                self._MoveAbsolute,
                str(self.get_parameter("lift.action_name").value),
                callback_group=self._io_cbg,
            )
            self._lift_position_client = self.create_client(
                self._GetPosition,
                str(self.get_parameter("lift.position_service").value),
                callback_group=self._io_cbg,
            )
            # Seed and refresh the spine position between goals; during a goal the
            # action feedback supplies it at 10 Hz.
            self.create_timer(
                float(self.get_parameter("lift.position_poll_period_s").value),
                self._poll_lift_position,
                callback_group=self._io_cbg,
            )
            # The lift's ENTIRE goal lifecycle -- every send, every cancel, every
            # rclpy/DDS call the spine can be slow to answer -- runs on this thread.
            # _tick_lift only calls submit(). Started last so nothing can reach a
            # half-built driver.
            self._lift_worker = LiftJogWorker(
                self._run_lift_tick,
                on_error=lambda exc: self.get_logger().error(
                    "lift jog step failed: %s" % exc, throttle_duration_sec=5.0
                ),
            )
            self._lift_worker.start()
            self.get_logger().info(
                "lift module enabled: action=%s range=[%.3f, %.3f] m"
                % (
                    self.get_parameter("lift.action_name").value,
                    float(self.get_parameter("lift.min_position_m").value),
                    float(self.get_parameter("lift.max_position_m").value),
                )
            )

        self.create_timer(1.0 / self._hz, self._on_tick, callback_group=self._tick_cbg)

    def _on_gate_state(self, topic, msg):
        with self._gate_lock:
            self._base_gate_states[topic] = (msg.data, time.monotonic())

    def _base_gate_ok(self, now):
        """True when the WHOLE stack is in the operating/teleop state.

        Delegates to the unit-tested franka_vr.base_twist.gate_open: EVERY configured
        coordinator must report FOLLOWING and its message must be fresher than
        GATE_MAX_AGE_S (the topic is TRANSIENT_LOCAL, so a dead coordinator's last
        FOLLOWING would otherwise keep the base drivable forever). No configured gate
        topic => explicitly ungated, which is only used for phase-1 base-only bring-up.
        """
        with self._gate_lock:
            entries = list(self._base_gate_states.values())
        return gate_open(entries, now)

    def _collect_vr_infos(self):
        """One get_info() per arm pipeline == per Quest reader thread.

        Replaces the single-policy version from Task 10. The base and lift watchdogs
        take the WORST age across these, so a half-dead Quest link stops the platform.
        The primary (right-hand) policy is first, so vr_infos[0] stays the UI/base source.
        """
        return [self._primary.vr.get_info()] + [
            arm.vr.get_info() for arm in self._arms if arm is not self._primary
        ]

    def _on_tick(self):
        # get_info() is a dict read off each reader thread's cached state -- cheap
        # enough to call once here and once inside each arm's tick().
        now = time.monotonic()
        vr_infos = self._collect_vr_infos()
        vr_info = vr_infos[0]
        self._log_dry_run(now)
        self._tick_base(vr_infos, now)
        self._tick_lift(vr_infos, now)
        if self._ui_navigation_enabled:
            self._publish_ui_events(vr_info)
        elif self._review_events_enabled:
            self._publish_review_event(vr_info)
        # Exception isolation lives in franka_vr.arm_pipeline.tick_all_arms (ROS-free,
        # unit tested); throttled so a persistent per-arm fault can't flood the log.
        tick_all_arms(
            self._arms, self,
            lambda msg: self.get_logger().error(msg, throttle_duration_sec=5.0),
        )
        self._check_end_effector_frames()

    def _check_end_effector_frames(self):
        """Report each arm's Desk flange->EE offset, and any disagreement between arms.

        Touches the logger only when a value CHANGES, so steady state costs one tuple
        comparison per arm per tick. Worth doing every run rather than once at startup:
        F_T_EE can be changed in Desk while this node is up.
        """
        changed = False
        for arm in self._arms:
            with arm.lock:
                f_t_ee = arm.f_t_ee
            if f_t_ee is None or f_t_ee == arm.f_t_ee_seen:
                continue
            arm.f_t_ee_seen = f_t_ee
            changed = True
            warning = f_t_ee_warning(arm.cfg.key, f_t_ee)
            if warning is None:
                self.get_logger().info(
                    "arm '%s': Desk flange->EE offset is zero -- teleop IK and the "
                    "measured pose agree on the flange." % arm.cfg.key
                )
            else:
                self.get_logger().warning(warning)
        if not changed:
            return
        cross = f_t_ee_cross_arm_warning(
            [(arm.cfg.key, arm.f_t_ee_seen) for arm in self._arms]
        )
        if cross is not None:
            self.get_logger().warning(cross)

    def _log_dry_run(self, now):
        """Dry-run only: each hand's raw pose and the same pose in that arm's frame.

        This is the compensating control for a gap admitted in the plan -- nothing in
        CI asserts hand-axis-to-robot-axis, because the remap lives in
        oculus_controller.py, which opens an adb reader at import. So the mapping has
        to be readable before anything is live, and this is where it is read.

        The mapping applied here is VRPolicy._process_reading's non-stock translation
        path: global_to_env_mat (the rmat_reorder permutation) applied to the hand pose.
        Under stock_mapping VRPolicy additionally rotates by the pose captured at
        engage, which cannot be shown for a clutch that dry-run holds open; the mobile
        stack runs stock_mapping: false.
        """
        if self._dry_run_source is None or now - self._dry_run_logged_at < DRY_RUN_LOG_PERIOD_S:
            return
        self._dry_run_logged_at = now
        transforms, _ = self._dry_run_source.get_transformations_and_buttons()
        if not transforms:
            self.get_logger().info("dry run: no fresh WebXR frame")
            return
        for arm in self._arms:
            hand = "r" if arm.cfg.right_controller else "l"
            pose = transforms.get(hand)
            if pose is None:
                continue
            raw = np.asarray(pose)[:3, 3]
            mapped = (arm.vr.global_to_env_mat @ np.asarray(pose))[:3, 3]
            self.get_logger().info(
                "dry run %s(%s): hand xyz=(%+.3f, %+.3f, %+.3f) -> robot xyz=(%+.3f, %+.3f, %+.3f)"
                % (arm.cfg.key, hand, raw[0], raw[1], raw[2], mapped[0], mapped[1], mapped[2])
            )

    def _declare_arm(self, key):
        """Declare and read one arm.<key>.* parameter block."""
        def p(name, default, descriptor=None):
            full = f"arm.{key}.{name}"
            if descriptor is None:
                self.declare_parameter(full, default)
            else:
                self.declare_parameter(full, default, descriptor)
            return self.get_parameter(full).value

        stock_mapping = bool(p("stock_mapping", False))
        return ArmPipelineConfig(
            key=key,
            vr_controller=str(p("vr_controller", key)),
            source_topic=str(p("source_topic", f"/{key}/source/vr/joint_states")),
            engaged_topic=str(p("engaged_topic", f"/{key}/source/vr/engaged")),
            action_topic=str(p("action_topic", f"/{key}/leader/vr/joint_velocity")),
            cartesian_topic=str(p("cartesian_topic", f"/{key}/leader/vr/cartesian_pose")),
            gripper_topic=str(
                p("gripper_topic",
                  f"/{key}/leader/gripper/gripper_client/target_gripper_width_percent")
            ),
            robot_state_topic=str(
                p("robot_state_topic", f"/{key}_franka_robot_state_broadcaster/robot_state")
            ),
            gripper_state_topic=str(
                p("gripper_state_topic", f"/{key}/follower/gripper/joint_states")
            ),
            frame_id=str(p("frame_id", f"{key}_fr3v2_link0")),
            stock_mapping=stock_mapping,
            gripper_invert=bool(p("gripper_invert", False)),
            rmat_reorder=resolve_rmat_reorder(
                # [0, 0, 0, 0] is the declarable "unset" default for an integer array in
                # rclpy. It is a TRUTHY list, so it must be filtered to an empty list (or
                # None) before resolve_rmat_reorder sees it -- passing it through raises
                # "magnitudes must be a permutation of 1..4".
                [v for v in p(
                    "rmat_reorder", [0, 0, 0, 0],
                    ParameterDescriptor(type=ParameterType.PARAMETER_INTEGER_ARRAY),
                ) if v] or None,
                stock_mapping,
            ),
            base_rotation_rpy=tuple(
                float(v) for v in p("base_rotation_rpy", [0.0, 0.0, 0.0])
            ),
            pos_action_gain=float(p("pos_action_gain", 5.0)),
            rot_action_gain=float(p("rot_action_gain", 2.0)),
            gripper_action_gain=float(p("gripper_action_gain", 3.0)),
            spatial_rotation=bool(p("spatial_rotation", False)),
        )

    def _tick_base(self, vr_infos, now):
        if self._base is None:
            return
        primary = vr_infos[0]
        twist = self._base.update(
            primary.get("rightJS"),
            primary.get("leftJS"),
            self._base_gate_ok(now),
            worst_stick_age_s(vr_infos, now),
            now,
        )
        msg = TwistStamped()
        # SwerveDriveController computes staleness as (now - header.stamp) against
        # cmd_vel_timeout; an unset stamp reads as infinitely stale.
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._base_frame_id
        msg.twist.linear.x = twist.vx
        msg.twist.linear.y = twist.vy
        msg.twist.angular.z = twist.wz
        self._pub_base.publish(msg)

    def _poll_lift_position(self):
        """Keep the spine position fresh between goals (async, never blocks).

        Also the ONLY place that runs the two rmw graph queries this module needs.
        Both are refreshed here, on the io thread, so the tick thread never issues
        one -- see _send_lift_goal.
        """
        ready = self._lift_action.server_is_ready()
        was_ready, self._lift_server_ready = self._lift_server_ready, ready
        if was_ready and not ready:
            # The server is gone, so the request it never answered never will be, and
            # LiftJogDriver blocks the next one until the previous resolves. This is
            # that block's release valve -- see LiftJogDriver.on_server_lost.
            self.get_logger().warning("spine action server lost; releasing the lift jog")
            with self._lift_lock:
                self._lift_goal_handle = None
                self._lift_driver.on_server_lost()
        with self._lift_lock:
            if self._lift_goal_handle is not None:
                return  # action feedback is supplying it at 10 Hz
        if not self._lift_position_client.service_is_ready():
            return
        # self._GetPosition, not a module-level import: franka_spine_msgs only exists
        # in the jazzy-pin image, so the type is imported inside the lift.enabled guard.
        future = self._lift_position_client.call_async(self._GetPosition.Request())
        future.add_done_callback(self._on_lift_position_response)

    def _on_lift_position_response(self, future):
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001 - a dead service must not kill the node
            self.get_logger().warning("spine get_position failed: %s" % exc, throttle_duration_sec=5.0)
            return
        if response is not None and getattr(response, "success", False):
            with self._lift_lock:
                self._lift_driver.set_position(response.position)

    def _tick_lift(self, vr_infos, now):
        if self._lift is None:
            return
        primary = vr_infos[0]
        left_js = primary.get("leftJS") or (0.0, 0.0)
        try:
            axis = float(left_js[1])
        except (IndexError, TypeError, ValueError):
            axis = 0.0
        # Same gate as the base: every coordinator FOLLOWING and fresh, AND no stale
        # stick source on either hand (worst_stick_age_s). A half-live Quest link halts
        # the jog just as it zeroes the base twist.
        stick_age = worst_stick_age_s(vr_infos, now)
        enabled = self._base_gate_ok(now) and stick_age <= self._lift_input_timeout_s
        #  HAND-OFF, not work. This thread also publishes both arms' follower targets
        #  (0.5 s staleness watchdog) and the base cmd_vel (velocity-discontinuity
        #  reflex), and NOTHING that talks to the spine can be given a latency bound:
        #  the real server blocks inside its execute callback for the whole physical
        #  motion, so even send_goal_async's DDS write can stall. submit() is a tuple
        #  swap under a lock held for a few instructions; the worker thread does the
        #  rest. See franka_vr.lift_jog.LiftJogWorker.
        self._lift_worker.submit(axis, enabled, now)

    def _run_lift_tick(self, axis, enabled, now):
        """One lift step, ON THE LIFT WORKER THREAD. Allowed to block for seconds.

        Everything the 15 Hz tick used to do inline. _send_lift_goal /
        _cancel_lift_goal are reached from here, so their rclpy calls -- and whatever
        the spine action server makes of them -- are off the publishing path.

        The decision runs under _lift_lock, the CALL does not. A lift step produces at
        most one action call (LiftJogDriver.tick is O(1) in requests), so it is staged
        in _lift_pending_call and issued once the lock is dropped. Holding the lock
        across it would put the block back on the critical path by another route:
        rclpy's MultiThreadedExecutor runs every callback out of one 3-thread pool,
        the io-thread action callbacks all take _lift_lock, and three of them parked
        on a lock held for seconds leaves no pool thread for the 15 Hz timer.
        """
        with self._lift_lock:
            self._lift_pending_call = None
            self._lift_driver.tick(axis, enabled, now)
            if self._lift_driver.is_idle():
                #  Covers the goal-timeout watchdog firing under us: the tracker
                #  released the goal, so the handle must go with it.
                self._lift_goal_handle = None
            pending, self._lift_pending_call = self._lift_pending_call, None
        if pending is None:
            return
        try:
            pending()
        except Exception as exc:  # noqa: BLE001 - a dead client must not wedge the jog
            #  The request never made it onto the wire, so nothing will ever resolve
            #  it: release the whole lifecycle rather than sit on a phantom goal.
            self.get_logger().warning(
                "spine action call failed: %s" % exc, throttle_duration_sec=5.0
            )
            with self._lift_lock:
                self._lift_goal_handle = None
                self._lift_driver.on_server_lost()

    def _send_lift_goal(self, position, velocity):
        """Stage one MoveAbsolute goal. Worker thread, under _lift_lock."""
        #  Cached, NOT ActionClient.server_is_ready(). That call is an rmw graph query
        #  (rcl_action_server_is_available fans out to five
        #  rcl_service_server_is_available lookups, each taking the DDS participant
        #  lock); _poll_lift_position refreshes the flag at 2 Hz on the io thread
        #  instead, and is also where a server that VANISHED is detected and the jog
        #  released. Worst cost of the staleness: up to one poll period of extra
        #  jog-start latency, or one goal request published at a server that just went
        #  away -- which the same poll then cleans up.
        if not self._lift_server_ready:
            self.get_logger().warning("spine action server not ready", throttle_duration_sec=5.0)
            return False
        goal = self._MoveAbsolute.Goal()
        goal.position = float(position)                  # metres
        goal.velocity = float(velocity)                  # m/s, must be > 0
        goal.acceleration = float(self._lift_accel)      # m/s^2, must be > 0
        goal.deceleration = float(self._lift_decel)      # m/s^2, must be > 0

        def issue():
            #  The DDS request write, issued by _run_lift_tick with NO lock held. It
            #  is allowed to take as long as the spine makes it take.
            future = self._lift_action.send_goal_async(
                goal, feedback_callback=self._on_lift_feedback
            )
            future.add_done_callback(self._on_lift_goal_response)

        self._lift_pending_call = issue
        return True

    def _cancel_lift_goal(self):
        """Stage the stop for the running goal. Worker thread, under _lift_lock.

        The handle is deliberately KEPT: upstream halts on cancel but only accepts
        the next goal once the result lands, which is what clears the tracker's
        CANCELLING state. Dropping it here (the old behaviour) is what let the jog
        re-arm mid-deceleration and spray rejected goals at the spine.
        """
        handle = self._lift_goal_handle
        if handle is None:
            return False
        self._lift_pending_call = lambda: handle.cancel_goal_async()
        return True

    def _on_lift_goal_response(self, future):
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning("spine goal send failed: %s" % exc, throttle_duration_sec=5.0)
            with self._lift_lock:
                self._lift_goal_handle = None
                self._lift_driver.on_goal_finished()
            return
        if handle is None or not handle.accepted:
            # Upstream rejects a goal while a motion is in progress; the state
            # machine simply retries on the next tick.
            self.get_logger().info("spine goal rejected", throttle_duration_sec=5.0)
            with self._lift_lock:
                self._lift_goal_handle = None
                self._lift_driver.on_goal_finished()
            return
        with self._lift_lock:
            self._lift_goal_handle = handle
            # True when the operator released or reversed while this goal was still
            # un-acknowledged -- cancel the instant it is accepted, or a released
            # stick is followed by a goal that starts moving anyway.
            cancel_now = self._lift_driver.on_goal_accepted(time.monotonic())
        # ALWAYS reap the result, cancelled or not. Two reasons, both load-bearing:
        # it is what tells us the spine has really stopped (and so will accept the
        # next goal), and rclpy frees the goal's feedback callback ONLY from the
        # get_result future -- _remove_pending_result_request in
        # rclpy/action/client.py is the single delete site for
        # ActionClient._feedback_callbacks. Skipping it on the cancel path leaked one
        # entry per cancelled goal for the life of the process.
        handle.get_result_async().add_done_callback(self._on_lift_result)
        if cancel_now:
            handle.cancel_goal_async()

    def _on_lift_feedback(self, feedback):
        with self._lift_lock:
            self._lift_driver.set_position(feedback.feedback.current_position)

    def _on_lift_result(self, future):
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning("spine goal result failed: %s" % exc, throttle_duration_sec=5.0)
            result = None
        with self._lift_lock:
            self._lift_goal_handle = None
            self._lift_driver.on_goal_finished()
        if result is not None and not getattr(result.result, "success", True):
            # Spine faults are SURFACED, not auto-retried (spec section 5). Recover with
            # `task mobile-duo:fault-reset`. Throttled: a stick held against a faulted
            # spine would otherwise log once per goal attempt, several times a second.
            self.get_logger().error(
                "spine motion failed: stop_by=%s error=%s"
                % (result.result.stop_by, result.result.error),
                throttle_duration_sec=5.0,
            )

    def _publish_ui_events(self, vr_info):
        # get_info() supplies neutral joystick defaults when Quest input is missing.
        # The repeat state transition is deliberately small and in-memory for the
        # 15 Hz control/hold timer.
        for event in self._ui_events.update(
            vr_info["rightJS"], bool(vr_info.get("success")), time.monotonic()
        ):
            self._pub_ui_event.publish(String(data=event))

    def _publish_review_event(self, vr_info):
        success_pressed = bool(vr_info.get("success"))
        failure_pressed = bool(vr_info.get("failure"))
        if success_pressed and not self._last_success_button:
            self._pub_review.publish(String(data="save"))
        elif failure_pressed and not self._last_failure_button:
            self._pub_review.publish(String(data="discard"))
        self._last_success_button = success_pressed
        self._last_failure_button = failure_pressed

    def destroy_node(self):
        # Shutdown path only: stop the lift worker before the action client it uses is
        # torn down. Never reached from the tick thread.
        worker = getattr(self, "_lift_worker", None)
        if worker is not None:
            worker.stop()
        return super().destroy_node()


def main():
    rclpy.init()
    node = VRTeleopNode()

    # GC tuning for a steady control loop: freeze everything allocated during
    # construction (moves it out of every future GC scan) and disable the cyclic
    # collector so a generational sweep can't inject a multi-ms pause mid-tick
    # (a late tick -> the 1 kHz follower holds a stale target -> visible jerk).
    # Per-tick numpy/message temporaries are freed by refcounting, not the cyclic
    # GC, so disabling is safe for a teleop session; re-enable if RSS grows.
    gc.collect()
    gc.freeze()
    gc.disable()

    # MultiThreadedExecutor so the timer (control tick) and the state/gripper
    # callbacks run concurrently in their separate callback groups.
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
