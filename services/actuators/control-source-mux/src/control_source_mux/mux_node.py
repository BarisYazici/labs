import threading
import time

import rclpy
from franka_msgs.msg import FrankaRobotState
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String

from control_source_mux.core import ControlSourceMuxCore


RT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.VOLATILE,
)
STATUS_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class ControlSourceMuxNode(Node):
    def __init__(self):
        super().__init__("control_source_mux")
        self.declare_parameter("control_hz", 15.0)
        self.declare_parameter("max_source_age_s", 0.5)
        self.declare_parameter("minimum_hold_ticks", 3)
        self.declare_parameter("active_source", "idle")
        self.declare_parameter(
            "vr_arm_topic", "/fr3/source/vr/joint_states"
        )
        self.declare_parameter(
            "policy_arm_topic", "/fr3/source/policy/joint_states"
        )
        self.declare_parameter(
            "vr_gripper_topic",
            "/fr3/leader/gripper/gripper_client/target_gripper_width_percent",
        )
        self.declare_parameter(
            "policy_gripper_topic",
            "/fr3/source/policy/gripper/gripper_client/"
            "target_gripper_width_percent",
        )
        self.declare_parameter(
            "robot_state_topic",
            "/fr3/franka_robot_state_broadcaster/robot_state",
        )
        self.declare_parameter("vr_engaged_topic", "/fr3/source/vr/engaged")
        self.declare_parameter(
            "arm_output_topic", "/fr3/follower/vr/joint_states"
        )
        self.declare_parameter(
            "gripper_output_topic",
            "/fr3/follower/gripper/gripper_client/"
            "target_gripper_width_percent",
        )
        self.declare_parameter("status_topic", "/fr3/control_source_mux/status")
        self.declare_parameter("robot_state_sample_hz", 50.0)

        control_hz = float(self.get_parameter("control_hz").value)
        if control_hz <= 0.0:
            raise ValueError("control_hz must be positive")
        robot_state_sample_hz = float(
            self.get_parameter("robot_state_sample_hz").value
        )
        if robot_state_sample_hz < control_hz:
            raise ValueError(
                "robot_state_sample_hz must be at least control_hz so every "
                "tick can HOLD on a measured pose newer than the tick period"
            )
        self._robot_state_period_s = 1.0 / robot_state_sample_hz
        self._robot_state_sampled_at: float | None = None
        initial_source = str(self.get_parameter("active_source").value)
        if initial_source != "idle":
            raise ValueError(
                "control_source_mux must start idle; select a source through "
                "set_parameters_atomically after its inputs are fresh"
            )
        self._core = ControlSourceMuxCore(
            max_source_age_s=float(
                self.get_parameter("max_source_age_s").value
            ),
            minimum_hold_ticks=int(
                self.get_parameter("minimum_hold_ticks").value
            ),
        )
        self._lock = threading.Lock()

        self._arm_publisher = self.create_publisher(
            JointState, self._topic("arm_output_topic"), RT_QOS
        )
        self._gripper_publisher = self.create_publisher(
            Float32, self._topic("gripper_output_topic"), 10
        )
        self._status_publisher = self.create_publisher(
            String, self._topic("status_topic"), STATUS_QOS
        )

        self.create_subscription(
            JointState,
            self._topic("vr_arm_topic"),
            lambda message: self._on_arm("vr", message),
            RT_QOS,
        )
        self.create_subscription(
            JointState,
            self._topic("policy_arm_topic"),
            lambda message: self._on_arm("policy", message),
            RT_QOS,
        )
        self.create_subscription(
            Float32,
            self._topic("vr_gripper_topic"),
            lambda message: self._on_gripper("vr", message),
            10,
        )
        self.create_subscription(
            Float32,
            self._topic("policy_gripper_topic"),
            lambda message: self._on_gripper("policy", message),
            10,
        )
        # Taken raw (serialized bytes) and downsampled in the callback: the
        # broadcaster publishes at the 1 kHz ros2_control rate, and letting
        # rclpy convert that message into Python -- ~25 nested messages per
        # sample -- cost ~0.9 ms each and pinned a full core, idle or not.
        # measured_q only feeds the HOLD fallback emitted at control_hz, so
        # robot_state_sample_hz samples are enough and the rest are dropped
        # while still serialized. Topic, type and QoS are unchanged.
        self.create_subscription(
            FrankaRobotState,
            self._topic("robot_state_topic"),
            self._on_robot_state,
            RT_QOS,
            raw=True,
        )
        self.create_subscription(
            Bool,
            self._topic("vr_engaged_topic"),
            self._on_vr_engaged,
            RT_QOS,
        )
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.create_timer(1.0 / control_hz, self._on_tick)
        self._publish_status("idle", "idle")

    def _topic(self, parameter_name: str) -> str:
        return str(self.get_parameter(parameter_name).value)

    def _on_arm(self, source: str, message: JointState):
        with self._lock:
            valid = self._core.update_arm(
                source, message.position, time.monotonic()
            )
        if not valid:
            self.get_logger().warning(
                f"rejected invalid {source} arm target; measured HOLD will be used"
            )

    def _on_gripper(self, source: str, message: Float32):
        with self._lock:
            valid = self._core.update_gripper(
                source, message.data, time.monotonic()
            )
        if not valid:
            self.get_logger().warning(
                f"rejected invalid {source} gripper command"
            )

    def _on_robot_state(self, data: bytes):
        now = time.monotonic()
        if (
            self._robot_state_sampled_at is not None
            and now - self._robot_state_sampled_at < self._robot_state_period_s
        ):
            return
        self._robot_state_sampled_at = now
        message = deserialize_message(data, FrankaRobotState)
        with self._lock:
            valid = self._core.update_measured_q(
                message.measured_joint_state.position
            )
        if not valid:
            self.get_logger().warning(
                "rejected robot state without exactly seven finite positions"
            )

    def _on_vr_engaged(self, message: Bool):
        with self._lock:
            self._core.update_vr_engaged(message.data, time.monotonic())

    def _on_set_parameters(self, parameters):
        requested = [
            parameter for parameter in parameters
            if parameter.name == "active_source"
        ]
        if not requested:
            return SetParametersResult(successful=True)
        if len(requested) != 1:
            return SetParametersResult(
                successful=False, reason="active_source specified more than once"
            )
        with self._lock:
            successful, reason = self._core.select(
                str(requested[0].value), time.monotonic()
            )
            source = self._core.active_source
        if successful:
            self.get_logger().info(f"active_source -> {source}")
            self._publish_status("switching", "source selection accepted")
        return SetParametersResult(successful=successful, reason=reason)

    def _on_tick(self):
        with self._lock:
            output = self._core.tick(time.monotonic())
        if output.arm is not None:
            target = JointState()
            target.header.stamp = self.get_clock().now().to_msg()
            target.position = list(output.arm)
            self._arm_publisher.publish(target)
        if output.gripper is not None:
            self._gripper_publisher.publish(Float32(data=output.gripper))
        self._publish_status(output.state, output.reason)

    def _publish_status(self, state: str, reason: str):
        with self._lock:
            source = self._core.active_source
        text = f"active_source={source} state={state}"
        if reason:
            text += f" reason={reason}"
        self._status_publisher.publish(String(data=text))


def _make_executor():
    """Prefer the event-driven executor to avoid the SingleThreadedExecutor
    wait-set rebuild that pins a CPU core at high input rates.

    The default rclpy ``SingleThreadedExecutor`` reconstructs its entire wait
    set (one context-manager per subscription/timer/guard) on nearly every
    wake. Because this node subscribes to several high-rate streams
    (robot_state ~1 kHz, VR and policy arm targets), the executor wakes at the
    incoming-message rate and that rebuild -- not the callbacks -- burns ~100%
    of a core even while ``active_source`` is idle. ``EventsExecutor`` is
    event-driven (no per-wake wait-set rebuild) and cuts idle CPU by ~4x while
    preserving callback/timer semantics. Fall back to the stock executor if the
    (currently experimental) class is unavailable so the node always comes up.
    """
    try:
        from rclpy.experimental.events_executor import EventsExecutor

        return EventsExecutor()
    except Exception:  # pragma: no cover - depends on rclpy build
        from rclpy.executors import SingleThreadedExecutor

        return SingleThreadedExecutor()


def main():
    rclpy.init()
    node = ControlSourceMuxNode()
    executor = _make_executor()
    executor.add_node(node)
    node.get_logger().info(
        f"spinning with {type(executor).__name__}"
    )
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()
