"""ROS 2 implementations of the platform client protocols.

Each client owns a small slice of the shared robot-service node: per-arm
controller-coordinator + control-source-mux access (``RosArmClient``), the
lift spine's franka_spine_msgs service set (``RosSpineClient``), and the
mobile base's drive-controller topics (``RosBaseClient``). All ROS I/O here
follows the same patterns already proven in ``control_mode.py`` (parameter
service clients under a lock) and ``franka_robot.py`` (TRANSIENT_LOCAL
state subscriptions).
"""

from __future__ import annotations

import threading
import time
from typing import Any, cast

import rclpy.client  # type: ignore
import rclpy.node  # type: ignore
import rclpy.qos  # type: ignore
from geometry_msgs.msg import TwistStamped  # type: ignore
from nav_msgs.msg import Odometry  # type: ignore
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue  # type: ignore
from rcl_interfaces.srv import GetParameters, SetParametersAtomically  # type: ignore
from std_msgs.msg import String  # type: ignore
from std_srvs.srv import Trigger  # type: ignore

from services.franka_robot import FrankaRobotService
from services.platform import ArmClient, BaseClient, PlatformService, SpineClient, SpineReading, SpineTransition
from services.platform_registry import BASE_CMD_VEL_OUT_TOPIC, BASE_ODOM_TOPIC, SPINE_NODE, ArmUnit, PlatformRegistry

# Controller-coordinator / control-source-mux service calls: same pattern as
# franka_robot.py's trigger_controller_coordinator (wait_for_service then a
# generous response timeout for the coordinator's own multi-step transitions).
ARM_SERVICE_TIMEOUT_S = 1.0
ARM_RESPONSE_TIMEOUT_S = 7.0

# Spine service calls: short service-wait, short response timeout — a slow or
# unreachable spine must surface as ros_reachable=False quickly, not stack a
# multi-second stall onto the platform status poll.
SPINE_SERVICE_TIMEOUT_S = 1.0
SPINE_RESPONSE_TIMEOUT_S = 5.0


def _call(
    client: rclpy.client.Client,
    request: object,
    service_timeout_s: float,
    response_timeout_s: float,
) -> object:
    """Issue a synchronous service call with independent wait/response timeouts."""
    if not client.wait_for_service(timeout_sec=service_timeout_s):
        raise RuntimeError(f"Service unavailable: {client.srv_name}")
    completed = threading.Event()
    future = client.call_async(request)
    future.add_done_callback(lambda _future: completed.set())
    completed.wait(timeout=response_timeout_s)
    if not future.done():
        raise RuntimeError(f"Service timed out: {client.srv_name}")
    return future.result()


class RosArmClient:
    """Per-arm coordinator + mux access over the shared robot-service node."""

    def __init__(self, node: rclpy.node.Node, unit: ArmUnit) -> None:
        """Create subscriptions and service clients for one arm's ROS surfaces."""
        self._unit = unit
        self._node = node
        self._io_lock = threading.Lock()
        self._state = "UNKNOWN"
        self._status_text: str | None = None
        state_qos = rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)
        self._state_sub = node.create_subscription(String, unit.state_topic, self._on_state, state_qos)
        self._status_sub = node.create_subscription(String, unit.mux_status_topic, self._on_status, state_qos)
        self._triggers = {
            action: node.create_client(Trigger, f"{unit.coordinator_namespace}/{action}")
            for action in ("get_ready", "start_operating", "stop")
        }
        self._get_params = node.create_client(GetParameters, f"{unit.mux_node}/get_parameters")
        self._set_params = node.create_client(SetParametersAtomically, f"{unit.mux_node}/set_parameters_atomically")
        self._state_changed = threading.Condition()

    def _on_state(self, msg: String) -> None:
        with self._state_changed:
            self._state = msg.data
            self._state_changed.notify_all()

    def _on_status(self, msg: String) -> None:
        with self._state_changed:
            self._status_text = msg.data
            self._state_changed.notify_all()

    def coordinator_state(self) -> str:
        """Return the cached coordinator state (no blocking ROS call)."""
        with self._state_changed:
            return self._state

    def trigger(self, action: str) -> None:
        """Invoke a controller-coordinator Trigger action, raising on failure/timeout."""
        client = self._triggers[action]
        if not client.wait_for_service(timeout_sec=ARM_SERVICE_TIMEOUT_S):
            raise RuntimeError(f"{action}: service unavailable ({client.srv_name})")
        completed = threading.Event()
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda _future: completed.set())
        completed.wait(timeout=ARM_RESPONSE_TIMEOUT_S)
        if not future.done():
            raise RuntimeError(f"{action}: timed out")
        result = future.result()
        if not result.success:
            raise RuntimeError(f"{action}: {result.message}")

    def wait_for_state(self, expected: set[str], timeout_s: float) -> None:
        """Block until the cached coordinator state is one of ``expected``.

        Checks the cache first: the state topic is TRANSIENT_LOCAL and its latched
        value can already have been delivered before this call is entered.

        Raises:
            RuntimeError: If the state is still outside ``expected`` at the deadline.
        """
        deadline = time.monotonic() + timeout_s
        with self._state_changed:
            while True:
                if self._state in expected:
                    return
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError(f"state is {self._state}, expected one of {sorted(expected)}")
                self._state_changed.wait(remaining)

    def get_active_source(self) -> str:
        """Read the mux's active_source parameter."""
        request = GetParameters.Request()
        request.names = ["active_source"]
        with self._io_lock:
            response = cast(
                Any, _call(self._get_params, request, ARM_SERVICE_TIMEOUT_S, ARM_RESPONSE_TIMEOUT_S)
            )
        if len(response.values) != 1:
            raise RuntimeError("control_source_mux returned no active_source parameter")
        value = response.values[0]
        if value.type != ParameterType.PARAMETER_STRING:
            raise RuntimeError("control_source_mux active_source is not a string")
        return str(value.string_value)

    def set_active_source(self, source: str) -> None:
        """Atomically update the mux's active_source parameter."""
        request = SetParametersAtomically.Request()
        request.parameters = [
            Parameter(
                name="active_source",
                value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=source),
            )
        ]
        with self._io_lock:
            response = cast(
                Any, _call(self._set_params, request, ARM_SERVICE_TIMEOUT_S, ARM_RESPONSE_TIMEOUT_S)
            )
        if not response.result.successful:
            reason = response.result.reason or "mux rejected active_source"
            raise RuntimeError(f"mux rejected active_source {source!r}: {reason}")

    def mux_status(self) -> str | None:
        """Return the cached mux status string, if any."""
        with self._state_changed:
            return self._status_text


class RosSpineClient:
    """franka_spine_msgs service client set.

    Imports the message types lazily: they only exist in the jazzy-pin image, so
    fr3_droid (v3.4.0) must not import them at module scope.
    """

    def __init__(self, node: rclpy.node.Node) -> None:
        """Create franka_spine_msgs service clients on the shared robot-service node."""
        from franka_spine_msgs.srv import FaultReset, GetPosition, GetSpineState, SwitchOn  # noqa: PLC0415

        self._node = node
        self._get_state = node.create_client(GetSpineState, f"{SPINE_NODE}/get_state")
        self._get_position = node.create_client(GetPosition, f"{SPINE_NODE}/get_position")
        self._switch_on = node.create_client(SwitchOn, f"{SPINE_NODE}/switch_on")
        self._fault_reset = node.create_client(FaultReset, f"{SPINE_NODE}/fault_reset")
        self._types = (GetSpineState, GetPosition, SwitchOn, FaultReset)

    def _call(self, client: rclpy.client.Client, request: object) -> Any:  # noqa: ANN401
        return _call(client, request, SPINE_SERVICE_TIMEOUT_S, SPINE_RESPONSE_TIMEOUT_S)

    def get_state(self) -> SpineReading:
        """Read the spine's current state over its ROS get-state service."""
        get_spine_state = self._types[0]
        response = cast(Any, self._call(self._get_state, get_spine_state.Request()))
        return SpineReading(
            state=response.state,
            error_code=response.error_code,
            error_description=response.error_description,
            success=response.success,
        )

    def get_position_m(self) -> float:
        """Read the spine's current position in meters."""
        get_position = self._types[1]
        response = cast(Any, self._call(self._get_position, get_position.Request()))
        return float(response.position_m)

    def switch_on(self) -> SpineTransition:
        """Command the spine into the ``SwitchedOn`` state."""
        switch_on = self._types[2]
        response = cast(Any, self._call(self._switch_on, switch_on.Request()))
        return SpineTransition(state=response.state, success=response.success, message=response.message)

    def fault_reset(self) -> SpineTransition:
        """Clear a fault and command the spine into the ``SwitchedOff`` state."""
        fault_reset = self._types[3]
        response = cast(Any, self._call(self._fault_reset, fault_reset.Request()))
        return SpineTransition(state=response.state, success=response.success, message=response.message)


class RosBaseClient:
    """Mobile base drive-controller topic subscriptions."""

    def __init__(self, node: rclpy.node.Node) -> None:
        """Subscribe to the swerve drive controller's cmd_vel_out and odom topics."""
        self._lock = threading.Lock()
        self._last_twist_at: float | None = None
        self._last_odom_at: float | None = None
        qos = rclpy.qos.QoSProfile(depth=1)
        self._twist_sub = node.create_subscription(
            TwistStamped, BASE_CMD_VEL_OUT_TOPIC, self._on_twist, qos
        )
        self._odom_sub = node.create_subscription(Odometry, BASE_ODOM_TOPIC, self._on_odom, qos)

    def _on_twist(self, _msg: TwistStamped) -> None:
        with self._lock:
            self._last_twist_at = time.monotonic()

    def _on_odom(self, _msg: Odometry) -> None:
        with self._lock:
            self._last_odom_at = time.monotonic()

    def last_twist_age_s(self) -> float | None:
        """Return seconds since the last cmd_vel_out message, or None if never received."""
        with self._lock:
            last = self._last_twist_at
        return None if last is None else time.monotonic() - last

    def last_odom_age_s(self) -> float | None:
        """Return seconds since the last odometry message, or None if never received."""
        with self._lock:
            last = self._last_odom_at
        return None if last is None else time.monotonic() - last


def build_platform_service(registry: PlatformRegistry, robot_service: FrankaRobotService) -> PlatformService:
    """Build a ``PlatformService`` wired to real ROS clients for ``registry``'s units.

    Raises:
        RuntimeError: If the robot service's ROS node is unavailable.
    """
    if robot_service.node is None:
        raise RuntimeError("ROS2 node unavailable; cannot build the platform service")
    node = robot_service.node

    arm_clients: dict[str, ArmClient] = {unit.name: RosArmClient(node, unit) for unit in registry.arms}
    spine_client: SpineClient | None = RosSpineClient(node) if registry.has_spine else None
    base_client: BaseClient | None = RosBaseClient(node) if registry.has_base else None

    return PlatformService(
        registry=registry,
        arm_clients=arm_clients,
        spine_client=spine_client,
        base_client=base_client,
    )
