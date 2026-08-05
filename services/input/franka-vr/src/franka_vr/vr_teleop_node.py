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
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String
from geometry_msgs.msg import PoseStamped, TwistStamped
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from franka_msgs.msg import FrankaRobotState

from droid.controllers.oculus_controller import VRPolicy
from franka_ik import QPIKSolver, TeleopMapper, pose_to_xyz_euler, xyz_euler_to_pos_quat
from franka_vr.ui_events import QuestUIEventRepeater
from franka_vr.base_twist import BaseTwistMapper, gate_open, worst_stick_age_s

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

        self._ik = QPIKSolver()  # stock-faithful constrained-QP IK (the only backend)
        self._vr = VRPolicy(stock_mapping=bool(self.get_parameter("stock_mapping").value))
        # VRPolicy/OculusReader has now opened the adb link to the Quest; pin the
        # proximity sensor "worn" so doffing the headset doesn't pause the app and
        # kill the pose stream. Persists until the Quest reboots (re-sent each run).
        disable_quest_proximity(self.get_logger())
        self._mapper = TeleopMapper(self._ik, control_hz=int(self._hz),
                                    gripper_invert=bool(self.get_parameter("gripper_invert").value))

        self._lock = threading.Lock()
        self._cart = np.zeros(6)         # x,y,z,r,p,yaw
        self._q = np.zeros(7)
        self._dq = np.zeros(7)
        self._gripper_pct = 0.0
        self._have_state = False

        # Decouple state ingestion from the control tick: with a MultiThreadedExecutor
        # the timer (IK solve) and the state/gripper callbacks run on separate threads,
        # so the IK can't starve _on_state and a state burst can't delay the tick.
        self._tick_cbg = MutuallyExclusiveCallbackGroup()
        self._io_cbg = MutuallyExclusiveCallbackGroup()

        self.create_subscription(FrankaRobotState,
                                 f"/{ns}/franka_robot_state_broadcaster/robot_state",
                                 self._on_state, RT_QOS, callback_group=self._io_cbg)
        self.create_subscription(JointState,
                                 f"/{ns}/follower/gripper/joint_states",
                                 self._on_gripper, RT_QOS, callback_group=self._io_cbg)
        # Absolute joint targets are source-only. The control-source mux is the
        # sole publisher to the franka_ros2 follower controller.
        self._pub_control = self.create_publisher(
            JointState, self.get_parameter("arm_source_topic").value, RT_QOS
        )
        self._pub_engaged = self.create_publisher(
            Bool, self.get_parameter("engaged_topic").value, RT_QOS
        )
        # Action + gripper stay on LEADER topics for recording. The mux subscribes
        # to the leader gripper and alone publishes the Robotiq follower command.
        # dq goes in .position because the dataset-builder's JointState action
        # reader extracts .position.
        # Kept RELIABLE (default) on purpose: this is the RECORDED dataset action path — we
        # do not want best-effort drops in the captured trajectory. (Only the live CONTROL
        # path above is best-effort.)
        self._pub_action = self.create_publisher(JointState, f"/{ns}/leader/vr/joint_velocity", 10)
        # Commanded ABSOLUTE cartesian target, captured PRE-IK (DROID action space).
        # RELIABLE like _pub_action: this is a recorded dataset action path.
        self._pub_cart_action = self.create_publisher(PoseStamped, f"/{ns}/leader/vr/cartesian_pose", 10)
        self._pub_grip = self.create_publisher(Float32,
                                               f"/{ns}/leader/gripper/gripper_client/target_gripper_width_percent", 10)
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
        self.create_timer(1.0 / self._hz, self._on_tick, callback_group=self._tick_cbg)

    def _on_state(self, msg: FrankaRobotState):
        # v3.4.0: o_t_ee is geometry_msgs/PoseStamped (pos + quat), not a raw 16-float matrix.
        # Do the quaternion->euler conversion OUTSIDE the lock so the critical section is just
        # the field assignments — keeps it from blocking a concurrent _on_tick snapshot (the
        # executor is now multi-threaded, so _on_state and _on_tick can run in parallel).
        p = msg.o_t_ee.pose.position
        o = msg.o_t_ee.pose.orientation
        cart = pose_to_xyz_euler([p.x, p.y, p.z], [o.x, o.y, o.z, o.w])
        q = np.array(msg.measured_joint_state.position[:7])
        dq = np.array(msg.measured_joint_state.velocity[:7])
        with self._lock:
            self._cart = cart
            self._q = q
            self._dq = dq
            self._have_state = True

    def _on_gripper(self, msg: JointState):
        if msg.position:
            with self._lock:
                self._gripper_pct = float(msg.position[0])

    def _on_tick(self):
        now = time.monotonic()
        vr_infos = self._collect_vr_infos()
        vr_info = vr_infos[0]
        self._tick_base(vr_infos, now)
        movement_enabled = vr_info["movement_enabled"]
        # Publish every control tick, including before robot feedback is ready,
        # so the mux can safely require a fresh disengaged state before selecting VR.
        self._pub_engaged.publish(Bool(data=bool(movement_enabled)))
        if self._ui_navigation_enabled:
            self._publish_ui_events(vr_info)
        else:
            self._publish_review_event(vr_info)

        with self._lock:
            if not self._have_state:
                return
            robot_state = {
                "cartesian_position": np.concatenate([self._cart[:3], self._cart[3:]]),
                "joint_positions": self._q.copy(),
                "joint_velocities": self._dq.copy(),
                "gripper_position": self._gripper_pct,
            }
        info_obs = {"robot_state": robot_state}
        if not movement_enabled:
            # Keep the VR source fresh while disengaged so the mux can validate a
            # safe handoff. The mux remains the sole follower-target publisher and
            # emits its own measured HOLD when VR does not own control.
            hold = JointState()
            hold.header.stamp = self.get_clock().now().to_msg()
            hold.position = robot_state["joint_positions"].tolist()
            self._pub_control.publish(hold)
            return
        action7, info = self._vr.forward(info_obs, include_info=True)
        out = self._mapper.compute(action7, info, robot_state)

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.position = out["q_target"].tolist()
        self._pub_control.publish(js)

        act = JointState()
        act.header.stamp = js.header.stamp
        act.position = out["dq_action"].tolist()  # dq in .position (dataset-builder reads .position)
        self._pub_action.publish(act)

        pose = PoseStamped()
        pose.header.stamp = js.header.stamp
        pose.header.frame_id = f"{self._ns}_link0"
        pos, quat = xyz_euler_to_pos_quat(out["target_cartesian"])
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = pos
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = quat
        self._pub_cart_action.publish(pose)

        self._pub_grip.publish(Float32(data=float(out["gripper_width_pct"])))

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
        """One get_info() per Quest reader thread feeding this process.

        Task 15 replaces the body with one entry per arm pipeline; the base and lift
        watchdogs then take the WORST age across all of them.
        """
        return [self._vr.get_info()]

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
