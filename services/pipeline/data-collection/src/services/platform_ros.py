"""ROS 2 implementations of the platform client protocols.

Each client owns a small slice of the shared robot-service node: per-arm
controller-coordinator + control-source-mux access (``RosArmClient``), the
lift spine's franka_spine_msgs service set (``RosSpineClient``), and the
mobile base's drive-controller topics (``RosBaseClient``). All ROS I/O here
follows the same patterns already proven in ``control_mode.py`` (parameter
service clients under a lock) and ``franka_robot.py`` (TRANSIENT_LOCAL
state subscriptions).

Construction order matters: the shared node is already spun by a live executor
thread, and the state/status topics are TRANSIENT_LOCAL, so a latched sample can
be delivered the instant ``create_subscription`` returns — before the rest of
``__init__`` runs. Every client below initializes its locks/conditions/caches
*before* creating any subscription, so a callback firing mid-``__init__`` never
touches an attribute that doesn't exist yet (that would raise inside the
executor's spin loop and take every subscription on the shared node down with
it).
"""

from __future__ import annotations

import threading
import time
from typing import Any, cast

import rclpy.client  # type: ignore
import rclpy.node  # type: ignore
import rclpy.qos  # type: ignore
from controller_manager_msgs.srv import ListHardwareComponents, SetHardwareComponentState  # type: ignore
from geometry_msgs.msg import TwistStamped  # type: ignore
from lifecycle_msgs.msg import State  # type: ignore
from loguru import logger
from nav_msgs.msg import Odometry  # type: ignore
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue  # type: ignore
from rcl_interfaces.srv import GetParameters, SetParametersAtomically  # type: ignore
from std_msgs.msg import String  # type: ignore
from std_srvs.srv import Trigger  # type: ignore

from services.control_mode import MUX_RESPONSE_TIMEOUT_S, MUX_SERVICE_TIMEOUT_S
from services.franka_robot import FrankaRobotService
from services.platform import (
    HARDWARE_ACTIVE_STATE,
    ArmClient,
    BaseClient,
    PlatformService,
    SpineClient,
    SpineReading,
    SpineTransition,
)
from services.platform_registry import BASE_CMD_VEL_OUT_TOPIC, BASE_ODOM_TOPIC, SPINE_NODE, ArmUnit, PlatformRegistry

# Controller-coordinator Trigger calls (get_ready/start_operating/stop): these are
# user-initiated, possibly multi-step transitions, not on the status poll path, so a
# generous response timeout is fine — matches franka_robot.py's
# trigger_controller_coordinator.
ARM_SERVICE_TIMEOUT_S = 1.0
ARM_RESPONSE_TIMEOUT_S = 7.0

# Spine action calls (switch_on/fault_reset): also user-initiated transitions, not on
# the poll path.
SPINE_ACTION_SERVICE_TIMEOUT_S = 1.0
SPINE_ACTION_RESPONSE_TIMEOUT_S = 5.0

# Spine poll-path calls (get_state/get_position, read by PlatformService.status() on
# every GET /api/v1/platform): reuse the mux's short poll timeouts so an unreachable
# spine surfaces as ros_reachable=False quickly instead of stacking a multi-second
# stall onto the status poll.
SPINE_POLL_SERVICE_TIMEOUT_S = MUX_SERVICE_TIMEOUT_S
SPINE_POLL_RESPONSE_TIMEOUT_S = MUX_RESPONSE_TIMEOUT_S

# controller_manager hardware-lifecycle calls, on the fault-reset path only (never on
# the status poll). list_hardware_components is a cheap read of the resource manager's
# own bookkeeping; set_hardware_component_state runs the component's real lifecycle
# transitions, and FrankaHardwareInterface::on_activate does a blocking libfranka
# readOnce() against the arm inside it — hence the much longer response budget.
HARDWARE_SERVICE_TIMEOUT_S = 1.0
HARDWARE_LIST_RESPONSE_TIMEOUT_S = 3.0
HARDWARE_ACTIVATE_RESPONSE_TIMEOUT_S = 15.0


def _drop_pending_request(client: rclpy.client.Client, future: object) -> None:
    """Evict an abandoned service call from the client's pending-request map.

    ``rclpy`` files every ``call_async`` future in ``Client._pending_requests`` keyed by
    sequence number and only evicts it when the response is taken. A call that times out
    is therefore retained forever: on a spine or mux that has stopped answering, the
    status poll leaks one future (plus its request message) per tick for the lifetime of
    the process. Called from a ``finally`` and guarded on ``future.done()`` so a normal
    completed call is left alone; failure to evict is never worth failing the call over.
    """
    try:
        if not future.done():  # type: ignore[attr-defined]
            client.remove_pending_request(future)
    except Exception as e:  # pragma: no cover - defensive; rclpy version drift
        logger.debug(f"Could not drop pending request on {client.srv_name}: {e}")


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
    try:
        completed.wait(timeout=response_timeout_s)
        if not future.done():
            raise RuntimeError(f"Service timed out: {client.srv_name}")
        return future.result()
    finally:
        _drop_pending_request(client, future)


class RosArmClient:
    """Per-arm coordinator + mux access over the shared robot-service node."""

    def __init__(self, node: rclpy.node.Node, unit: ArmUnit) -> None:
        """Create subscriptions and service clients for one arm's ROS surfaces."""
        self._unit = unit
        self._node = node
        # Locks/conditions/caches first: a TRANSIENT_LOCAL latched sample can invoke
        # _on_state/_on_status the instant create_subscription() returns, below.
        self._io_lock = threading.Lock()
        self._state_changed = threading.Condition()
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
        # Hardware-lifecycle clients only exist for a rig that declares a component
        # name (fr3_mobile_duo). fr3_droid declares none, so no client is created and
        # the fault-reset flow skips the step outright -- see ArmUnit.hardware_component.
        self._list_hardware: rclpy.client.Client | None = None
        self._set_hardware_state: rclpy.client.Client | None = None
        if unit.hardware_component:
            cm = unit.controller_manager_namespace.rstrip("/")
            self._list_hardware = node.create_client(ListHardwareComponents, f"{cm}/list_hardware_components")
            self._set_hardware_state = node.create_client(
                SetHardwareComponentState, f"{cm}/set_hardware_component_state"
            )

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
        with self._io_lock:
            if not client.wait_for_service(timeout_sec=ARM_SERVICE_TIMEOUT_S):
                raise RuntimeError(f"{action}: service unavailable ({client.srv_name})")
            completed = threading.Event()
            future = client.call_async(Trigger.Request())
            future.add_done_callback(lambda _future: completed.set())
            try:
                completed.wait(timeout=ARM_RESPONSE_TIMEOUT_S)
                if not future.done():
                    raise RuntimeError(f"{action}: timed out")
                result = future.result()
            finally:
                _drop_pending_request(client, future)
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
        """Read the mux's active_source parameter.

        Uses the mux's short poll timeouts (same as ``control_mode.py``): this sits on
        the platform status poll path and must fail fast, not stack a multi-second
        stall onto ``GET /api/v1/platform``.
        """
        request = GetParameters.Request()
        request.names = ["active_source"]
        with self._io_lock:
            response = cast(Any, _call(self._get_params, request, MUX_SERVICE_TIMEOUT_S, MUX_RESPONSE_TIMEOUT_S))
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
            response = cast(Any, _call(self._set_params, request, MUX_SERVICE_TIMEOUT_S, MUX_RESPONSE_TIMEOUT_S))
        if not response.result.successful:
            reason = response.result.reason or "mux rejected active_source"
            raise RuntimeError(f"mux rejected active_source {source!r}: {reason}")

    def mux_status(self) -> str | None:
        """Return the cached mux status string, if any."""
        with self._state_changed:
            return self._status_text

    def _require_hardware(self, client: rclpy.client.Client | None) -> tuple[str, rclpy.client.Client]:
        """Return (component name, client), raising if this arm declares no component."""
        component = self._unit.hardware_component
        if not component or client is None:
            raise RuntimeError(
                f"Arm {self._unit.name!r} declares no ros2_control hardware component "
                "(embodiment.platform.hardware_component)"
            )
        return component, client

    def hardware_component_state(self) -> str:
        """Return this arm's hardware component's lifecycle state label.

        Reads the whole component list rather than a per-component service: the
        controller_manager exposes no "get one component's state" service, and
        ``list_hardware_components`` is the same call ``ros2 control
        list_hardware_components`` makes.

        Raises:
            RuntimeError: If the arm declares no component, the service is
                unavailable/times out, or the controller_manager does not know a
                component by that name (a wrong name in station config, which must
                not masquerade as "inactive").
        """
        component, client = self._require_hardware(self._list_hardware)
        with self._io_lock:
            response = cast(
                Any,
                _call(
                    client,
                    ListHardwareComponents.Request(),
                    HARDWARE_SERVICE_TIMEOUT_S,
                    HARDWARE_LIST_RESPONSE_TIMEOUT_S,
                ),
            )
        for entry in response.component:
            if str(entry.name) == component:
                return str(entry.state.label)
        known = ", ".join(sorted(str(entry.name) for entry in response.component)) or "none"
        raise RuntimeError(
            f"{self._unit.controller_manager_namespace} knows no hardware component "
            f"{component!r} (loaded components: {known})"
        )

    def activate_hardware_component(self) -> None:
        """Drive this arm's hardware component to ``active``.

        Raises:
            RuntimeError: If the arm declares no component, the service is
                unavailable/times out, or the controller_manager reports the
                transition as failed.
        """
        component, client = self._require_hardware(self._set_hardware_state)
        request = SetHardwareComponentState.Request()
        request.name = component
        request.target_state = State(id=State.PRIMARY_STATE_ACTIVE, label=HARDWARE_ACTIVE_STATE)
        logger.info(f"Activating hardware component {component!r} on {self._unit.controller_manager_namespace}")
        with self._io_lock:
            response = cast(
                Any,
                _call(
                    client,
                    request,
                    HARDWARE_SERVICE_TIMEOUT_S,
                    HARDWARE_ACTIVATE_RESPONSE_TIMEOUT_S,
                ),
            )
        if not response.ok:
            raise RuntimeError(
                f"set_hardware_component_state refused {component!r} -> active "
                f"(it reports {str(response.state.label)!r})"
            )


class RosSpineClient:
    """franka_spine_msgs service client set.

    Imports the message types lazily: they only exist in the jazzy-pin image, so
    fr3_droid (v3.4.0) must not import them at module scope.
    """

    def __init__(self, node: rclpy.node.Node) -> None:
        """Create franka_spine_msgs service clients on the shared robot-service node."""
        # No subscriptions here (only service clients, which don't fire callbacks on
        # creation), but the lock is still established before anything that could call
        # into this instance, for the same reason as RosArmClient/RosBaseClient.
        self._io_lock = threading.Lock()

        from franka_spine_msgs.srv import FaultReset, GetPosition, GetSpineState, SwitchOn  # noqa: PLC0415

        self._node = node
        self._get_state = node.create_client(GetSpineState, f"{SPINE_NODE}/get_state")
        self._get_position = node.create_client(GetPosition, f"{SPINE_NODE}/get_position")
        self._switch_on = node.create_client(SwitchOn, f"{SPINE_NODE}/switch_on")
        self._fault_reset = node.create_client(FaultReset, f"{SPINE_NODE}/fault_reset")
        self._types = (GetSpineState, GetPosition, SwitchOn, FaultReset)

    def get_state(self) -> SpineReading:
        """Read the spine's current state over its ROS get-state service.

        Field names verified against the live franka_spine_msgs/srv/GetSpineState
        response (``ros2 interface show``): ``state``, ``error_code``,
        ``error_description``, ``success`` — all already ``string``/``bool``, no
        numeric-enum coercion needed.
        """
        get_spine_state = self._types[0]
        with self._io_lock:
            response = cast(
                Any,
                _call(
                    self._get_state,
                    get_spine_state.Request(),
                    SPINE_POLL_SERVICE_TIMEOUT_S,
                    SPINE_POLL_RESPONSE_TIMEOUT_S,
                ),
            )
        return SpineReading(
            state=str(response.state),
            error_code=str(response.error_code),
            error_description=str(response.error_description),
            success=bool(response.success),
        )

    def get_position_m(self) -> float:
        """Read the spine's current position in meters.

        The live franka_spine_msgs/srv/GetPosition response field is ``position``
        (verified via ``ros2 interface show``), not ``position_m``. ``success``
        indicates whether the underlying REST call to the spine actually succeeded;
        when ``False`` the ``position`` field is not trustworthy, so this raises
        instead of silently returning it as truth.

        Raises:
            RuntimeError: If ``response.success`` is ``False``.
        """
        get_position = self._types[1]
        with self._io_lock:
            response = cast(
                Any,
                _call(
                    self._get_position,
                    get_position.Request(),
                    SPINE_POLL_SERVICE_TIMEOUT_S,
                    SPINE_POLL_RESPONSE_TIMEOUT_S,
                ),
            )
        if not response.success:
            raise RuntimeError("spine get_position REST call failed")
        return float(response.position)

    def switch_on(self) -> SpineTransition:
        """Command the spine into the ``SwitchedOn`` state."""
        switch_on = self._types[2]
        with self._io_lock:
            response = cast(
                Any,
                _call(
                    self._switch_on,
                    switch_on.Request(),
                    SPINE_ACTION_SERVICE_TIMEOUT_S,
                    SPINE_ACTION_RESPONSE_TIMEOUT_S,
                ),
            )
        return SpineTransition(state=str(response.state), success=bool(response.success), message=str(response.message))

    def fault_reset(self) -> SpineTransition:
        """Clear a fault and command the spine into the ``SwitchedOff`` state."""
        fault_reset = self._types[3]
        with self._io_lock:
            response = cast(
                Any,
                _call(
                    self._fault_reset,
                    fault_reset.Request(),
                    SPINE_ACTION_SERVICE_TIMEOUT_S,
                    SPINE_ACTION_RESPONSE_TIMEOUT_S,
                ),
            )
        return SpineTransition(state=str(response.state), success=bool(response.success), message=str(response.message))


class RosBaseClient:
    """Mobile base drive-controller topic subscriptions."""

    def __init__(self, node: rclpy.node.Node) -> None:
        """Subscribe to the swerve drive controller's cmd_vel_out and odom topics."""
        # Locks/caches first: see the module docstring — a fresh message could arrive
        # the instant create_subscription() returns, below.
        self._lock = threading.Lock()
        self._last_twist_at: float | None = None
        self._last_odom_at: float | None = None
        # Publisher QoS verified live (docker exec ... ros2 topic info -v): both
        # /swerve_drive_controller/cmd_vel_out and .../odom are RELIABLE, KEEP_LAST(1),
        # VOLATILE — the default QoSProfile(depth=1) reliability is RELIABLE, so no
        # BEST_EFFORT mismatch here.
        qos = rclpy.qos.QoSProfile(depth=1)
        self._twist_sub = node.create_subscription(TwistStamped, BASE_CMD_VEL_OUT_TOPIC, self._on_twist, qos)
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

    A declared spine whose ``franka_spine_msgs`` package is missing from this image
    (data-collection.dockerfile's ``deps`` stage colcon-builds it unconditionally so
    fr3_droid and fr3_mobile_duo share one image, but an image built before that
    stage existed, or a partial/rolled-back deploy, can still hit this) must not
    take the whole app down: the spine client is left unconstructed and the
    registry's declaration plus the failure reason travel into ``PlatformService``
    so ``/api/v1/platform`` can still surface a per-unit spine error instead of a
    missing/absent spine block.

    Raises:
        RuntimeError: If the robot service's ROS node is unavailable.
    """
    if robot_service.node is None:
        raise RuntimeError("ROS2 node unavailable; cannot build the platform service")
    node = robot_service.node

    arm_clients: dict[str, ArmClient] = {unit.name: RosArmClient(node, unit) for unit in registry.arms}

    spine_client: SpineClient | None = None
    spine_error: str | None = None
    if registry.has_spine:
        try:
            spine_client = RosSpineClient(node)
        except ModuleNotFoundError as exc:
            spine_error = f"franka_spine_msgs not installed in this image ({exc})"
            logger.error(f"Spine declared but unavailable: {spine_error}")

    base_client: BaseClient | None = RosBaseClient(node) if registry.has_base else None

    return PlatformService(
        registry=registry,
        arm_clients=arm_clients,
        spine_client=spine_client,
        spine_error=spine_error,
        base_client=base_client,
    )
