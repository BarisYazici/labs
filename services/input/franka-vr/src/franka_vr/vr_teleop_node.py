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
from geometry_msgs.msg import PoseStamped
from franka_msgs.msg import FrankaRobotState

from droid.controllers.oculus_controller import VRPolicy
from franka_ik import QPIKSolver, TeleopMapper, pose_to_xyz_euler, xyz_euler_to_pos_quat
from franka_vr.ui_events import QuestUIEventRepeater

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
        # Read grip state ONCE per tick, reused below to avoid a second get_info() call.
        vr_info = self._vr.get_info()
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
