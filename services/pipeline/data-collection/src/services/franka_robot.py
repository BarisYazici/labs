from __future__ import annotations

import threading
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor

import rclpy  # type: ignore
import rclpy.client  # type: ignore
import rclpy.subscription  # type: ignore
from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController  # type: ignore
from lifecycle_msgs.msg import State  # type: ignore
from loguru import logger
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue  # type: ignore
from rcl_interfaces.srv import SetParameters  # type: ignore
from std_msgs.msg import String  # type: ignore
from std_srvs.srv import Trigger  # type: ignore

from configs.station import StationConfig
from services.platform_registry import DEFAULT_ROBOT_STATE_BROADCASTER
from services.robot import BaseRobotService


class FrankaRobotService(BaseRobotService):
    """RobotService implementation for Franka robots.

    Manages ROS 2 communication with Franka FR3 controller coordinators:
    subscribes to their state topics, exposes service-call helpers, and
    publishes joint states for teleoperation and replay workflows.
    """

    def __init__(self, station_config: StationConfig) -> None:
        """Initialize the Franka robot service and set up ROS 2 controller coordinator resources."""
        self._controller_coordinator_clients: dict[str, dict[str, rclpy.client.Client]] = {}
        # Lazily-created clients for the franka_policy node, keyed by full service name.
        self._policy_trigger_clients: dict[str, rclpy.client.Client] = {}
        self._policy_param_clients: dict[str, rclpy.client.Client] = {}
        # Lazily-created controller_manager clients (hardware lifecycle + controller
        # switch) for the recover/gravity-comp flows, keyed by full service name.
        self._cm_clients: dict[str, rclpy.client.Client] = {}
        self._controller_coordinator_state_subscribers: dict[str, rclpy.subscription.Subscription] = {}
        self._controller_coordinator_state_callbacks: list[Callable[[str, str], None]] = []
        self.controller_coordinator_states: dict[str, str] = {}
        self._state_changed = threading.Condition()
        self._state_callback_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="cc_state_cb")
        super().__init__(station_config)  # triggers _initialize_ros2()
        self._init_controller_coordinators()

    def _init_controller_coordinators(self) -> None:
        """Initialize service clients and state subscribers for the controller coordinators.

        One set of clients and one state subscriber per teleop robot with follower_device
        "franka_fr3" is created. The station config validation ensures unique
        (namespace, follower_device) pairs.
        """
        if self.node is None:
            logger.warning("ROS2 node not available, cannot initialize service clients")
            return

        for teleop_robot in self.station_config.embodiment.teleop_robots or []:
            if teleop_robot.config.follower_device == "franka_fr3":
                namespace = teleop_robot.config.namespace or ""
                prefix = f"/{namespace}" if namespace else ""

                self._controller_coordinator_clients[namespace] = {
                    "get_ready": self.node.create_client(Trigger, f"{prefix}/controller_coordinator/get_ready"),
                    "start_operating": self.node.create_client(
                        Trigger, f"{prefix}/controller_coordinator/start_operating"
                    ),
                    "stop": self.node.create_client(Trigger, f"{prefix}/controller_coordinator/stop"),
                }

                self.controller_coordinator_states[namespace] = "UNKNOWN"
                qos = rclpy.qos.QoSProfile(
                    depth=1,
                    durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
                )
                self._controller_coordinator_state_subscribers[namespace] = self.node.create_subscription(
                    String,
                    f"{prefix}/controller_coordinator/state",
                    lambda msg, ns=namespace: self._on_controller_coordinator_state(ns, msg),
                    qos,
                )

    def cleanup(self) -> None:
        """Shut down the state callback worker and delegate to the base cleanup."""
        try:
            self._state_callback_worker.shutdown(wait=False, cancel_futures=True)
        except Exception:
            logger.exception("Failed to shut down controller coordinator state callback worker")
        super().cleanup()

    def register_controller_coordinator_state_callback(self, cb: Callable[[str, str], None]) -> None:
        """Register a callback to be invoked when any controller coordinator state changes."""
        self._controller_coordinator_state_callbacks.append(cb)

    def _on_controller_coordinator_state(self, namespace: str, msg: String) -> None:
        """Notify listeners of a controller coordinator state change and update internal state.

        The user callbacks are dispatched onto a dedicated worker thread so that
        the ROS spin thread is not blocked.

        Args:
            namespace: The namespace identifying the controller coordinator.
            msg: The state message received from the topic.
        """
        if self.controller_coordinator_states.get(namespace) == msg.data:
            return
        new_state = msg.data
        logger.info(f"Controller coordinator {namespace!r} state changed to: {new_state}")
        self.controller_coordinator_states[namespace] = new_state
        with self._state_changed:
            self._state_changed.notify_all()
        callbacks = list(self._controller_coordinator_state_callbacks)

        def _invoke() -> None:
            for cb in callbacks:
                try:
                    cb(namespace, new_state)
                except Exception:
                    logger.exception(f"Controller coordinator state callback failed for {namespace!r}")

        self._state_callback_worker.submit(_invoke)

    def _get_mismatched_controller_coordinator_states(self, expected: set[str]) -> dict[str, str]:
        """Return a dict of controller coordinators whose current state does not match one of ``expected``.

        Returns an empty dict if all coordinators match.
        """
        return {
            namespace: state for namespace, state in self.controller_coordinator_states.items() if state not in expected
        }

    def wait_for_matching_controller_coordinator_states(self, expected: set[str], timeout: float = 3.0) -> None:
        """Block until all coordinators reach ``expected`` state or the timeout expires.

        Uses a ``threading.Condition`` notified by ``_on_controller_coordinator_state``
        so the calling thread wakes up immediately on state changes instead of
        polling.

        Args:
            expected: The set of valid coordinator states to wait for (e.g. ``{"READY"}``
                or ``{"SYNCING", "FOLLOWING"}``).
            timeout: The maximum time to wait for all coordinators to reach the expected state.

        Raises:
            RuntimeError: If not all coordinators reach ``expected`` within
                ``timeout`` seconds.
        """
        with self._state_changed:
            if self._state_changed.wait_for(
                lambda: not self._get_mismatched_controller_coordinator_states(expected),
                timeout=timeout,
            ):
                return
        pending = self._get_mismatched_controller_coordinator_states(expected)
        raise RuntimeError(f"Coordinator(s) did not reach {expected!r} within {timeout}s: {pending}")

    def _get_available_clients_for_action(self, action: str) -> list[rclpy.client.Client]:
        """Return clients that are available for ``action``, raising if any are not.

        Args:
            action: One of 'get_ready', 'start_operating', or 'stop'.

        Raises:
            RuntimeError: If one or more services are not available within the timeout.
        """
        unavailable: list[str] = []
        available_clients: list[rclpy.client.Client] = []
        for clients in self._controller_coordinator_clients.values():
            client = clients[action]
            if not client.wait_for_service(timeout_sec=5.0):
                unavailable.append(client.srv_name)
            else:
                available_clients.append(client)
        if unavailable:
            raise RuntimeError(f"Controller coordinator service(s) not available: {unavailable}")
        return available_clients

    def _check_trigger_results(self, futures: list[tuple[str, rclpy.Future]]) -> None:
        """Raise a RuntimeError if any service call timed out or returned a failure.

        Args:
            futures: List of (service_name, future) pairs to inspect.

        Raises:
            RuntimeError: If any future timed out or returned a failure response.
        """
        errors: list[str] = []
        for service_name, future in futures:
            if not future.done():
                errors.append(f"Service call to {service_name} timed out")
            else:
                result = future.result()
                if result.success:
                    logger.info(f"Successfully called {service_name}: {result.message}")
                else:
                    errors.append(f"Service {service_name} returned failure: {result.message}")
        if errors:
            raise RuntimeError(": ".join(errors))

    def trigger_controller_coordinator(self, action: str) -> None:
        """Trigger a controller coordinator state transition via ROS2 service call.

        Sends requests in parallel to all pre-initialized clients for the given action.

        Args:
            action: One of 'get_ready', 'start_operating', or 'stop'.
        """
        if self.node is None:
            raise RuntimeError("ROS2 node not available")

        num_coordinators = len(self._controller_coordinator_clients)
        logger.info(f"Triggering controller coordinator action {action!r} for {num_coordinators} coordinator(s)")

        available_clients = self._get_available_clients_for_action(action)

        # Timeout for service calls, should be longer than the controller coordinator's configured service timeout
        timeout_s = 7.0
        done_event = threading.Event()
        pending = [len(available_clients)]

        def _on_done(_f: rclpy.Future) -> None:
            pending[0] -= 1
            if pending[0] == 0:
                done_event.set()

        futures: list[tuple[str, rclpy.Future]] = []
        for client in available_clients:
            future = client.call_async(Trigger.Request())
            future.add_done_callback(_on_done)
            futures.append((client.srv_name, future))

        done_event.wait(timeout=timeout_s)
        self._check_trigger_results(futures)

    def ensure_operating(self, timeout: float = 8.0) -> None:
        """Drive the controller coordinator(s) to FOLLOWING (joint follower active).

        The franka_policy node's joint targets are only realized in the FOLLOWING
        state; in READY (gravity compensation) or IDLE they are ignored, which made
        "Start Inference" appear to hang in gravity comp (the policy engaged but the
        arm never moved). This brings the coordinator up to FOLLOWING so a
        subsequent policy engage actually drives the arm.

        Idempotent by current state: FOLLOWING -> no-op; READY -> start_operating;
        IDLE/UNKNOWN -> get_ready then start_operating. Never calls get_ready when
        already READY/FOLLOWING (that would drop the arm back to gravity comp).
        """
        states = self.controller_coordinator_states
        if states and all(s == "FOLLOWING" for s in states.values()):
            return
        # Enter READY (gravity comp) first only if some coordinator is below it.
        if any(s not in ("READY", "FOLLOWING", "SYNCING") for s in states.values()):
            self.trigger_controller_coordinator("get_ready")
            self.wait_for_matching_controller_coordinator_states({"READY"}, timeout=timeout)
        self.trigger_controller_coordinator("start_operating")
        self.wait_for_matching_controller_coordinator_states({"FOLLOWING"}, timeout=timeout)

    def _get_policy_trigger_client(self, service_name: str) -> rclpy.client.Client:
        """Return a cached Trigger client for ``service_name``, creating it on first use."""
        if self.node is None:
            raise RuntimeError("ROS2 node not available")
        client = self._policy_trigger_clients.get(service_name)
        if client is None:
            client = self.node.create_client(Trigger, service_name)
            self._policy_trigger_clients[service_name] = client
        return client

    def _get_policy_param_client(self, service_name: str) -> rclpy.client.Client:
        """Return a cached SetParameters client for ``service_name``, creating it on first use."""
        if self.node is None:
            raise RuntimeError("ROS2 node not available")
        client = self._policy_param_clients.get(service_name)
        if client is None:
            client = self.node.create_client(SetParameters, service_name)
            self._policy_param_clients[service_name] = client
        return client

    def trigger_policy_inference(self, action: str, namespace: str) -> None:
        """Trigger the franka_policy node start/stop via a ROS2 Trigger service call.

        Mirrors :meth:`trigger_controller_coordinator`: it waits for the service,
        issues an async call and validates the result with the same timeout logic.

        Args:
            action: Either ``"start"`` or ``"stop"``.
            namespace: The ROS2 namespace of the franka_policy node.

        Raises:
            ValueError: If ``action`` is not ``"start"`` or ``"stop"``.
            RuntimeError: If the node is unavailable, the service is not available,
                the call times out, or the node returns a failure response.
        """
        if action not in ("start", "stop"):
            raise ValueError(f"Invalid policy inference action {action!r}; expected 'start' or 'stop'")
        if self.node is None:
            raise RuntimeError("ROS2 node not available")

        prefix = f"/{namespace}" if namespace else ""
        service_name = f"{prefix}/franka_policy/{action}_policy"
        logger.info(f"Triggering policy inference action {action!r} via {service_name}")

        client = self._get_policy_trigger_client(service_name)
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"Policy inference service not available: {service_name}")

        timeout_s = 7.0
        done_event = threading.Event()
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda _f: done_event.set())
        done_event.wait(timeout=timeout_s)
        self._check_trigger_results([(service_name, future)])

    def is_policy_service_ready(self, namespace: str) -> bool:
        """Non-blocking check that the franka_policy start_policy service exists.

        Uses the cached client's graph query (no service call, no wait), so it is
        safe on the 200 ms status poll path.

        Args:
            namespace: The ROS2 namespace of the franka_policy node.
        """
        if self.node is None:
            return False
        prefix = f"/{namespace}" if namespace else ""
        client = self._get_policy_trigger_client(f"{prefix}/franka_policy/start_policy")
        return bool(client.service_is_ready())

    def set_policy_params(self, endpoint: str, task: str, namespace: str) -> dict[str, bool]:
        """Set the franka_policy node's ``endpoint`` and ``task`` ROS2 parameters.

        Mirrors :meth:`trigger_controller_coordinator` but uses the node's
        ``set_parameters`` service. Both parameters are set in a single call.
        Per-parameter failures (e.g. the node not yet declaring ``endpoint``)
        are reported via the returned mapping rather than raised, so callers can
        treat ``endpoint`` as best-effort while still acting on ``task``.

        Args:
            endpoint: Value for the ``endpoint`` parameter (target endpoint).
            task: Value for the ``task`` parameter (language instruction).
            namespace: The ROS2 namespace of the franka_policy node.

        Returns:
            A mapping of parameter name to whether it was set successfully.

        Raises:
            RuntimeError: If the node is unavailable, the service is not available,
                or the call times out.
        """
        if self.node is None:
            raise RuntimeError("ROS2 node not available")

        prefix = f"/{namespace}" if namespace else ""
        service_name = f"{prefix}/franka_policy/set_parameters"
        logger.info(f"Setting policy params via {service_name}: endpoint={endpoint!r} task={task!r}")

        client = self._get_policy_param_client(service_name)
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"Policy parameter service not available: {service_name}")

        request = SetParameters.Request()
        request.parameters = [
            Parameter(
                name="endpoint",
                value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=endpoint),
            ),
            Parameter(
                name="task",
                value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=task),
            ),
        ]

        timeout_s = 7.0
        done_event = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _f: done_event.set())
        done_event.wait(timeout=timeout_s)

        if not future.done():
            raise RuntimeError(f"Service call to {service_name} timed out")

        response = future.result()
        results: dict[str, bool] = {}
        for param, result in zip(request.parameters, response.results, strict=False):
            results[param.name] = bool(result.successful)
            if not result.successful:
                logger.warning(f"Failed to set policy param {param.name!r}: {result.reason}")
        return results

    # -- robot recovery / gravity-compensation -------------------------------

    def _get_cm_client(self, service_name: str, srv_type: type) -> rclpy.client.Client:
        """Return a cached controller_manager client for ``service_name``."""
        if self.node is None:
            raise RuntimeError("ROS2 node not available")
        client = self._cm_clients.get(service_name)
        if client is None:
            client = self.node.create_client(srv_type, service_name)
            self._cm_clients[service_name] = client
        return client

    def _call_sync(self, client: rclpy.client.Client, request, timeout_s: float = 8.0):
        """Issue an async service call and block for the result (or None on timeout)."""
        if not client.wait_for_service(timeout_sec=5.0):
            logger.warning(f"Service not available: {client.srv_name}")
            return None
        done_event = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _f: done_event.set())
        done_event.wait(timeout=timeout_s)
        if not future.done():
            logger.warning(f"Service call to {client.srv_name} timed out")
            return None
        return future.result()

    def _trigger_coordinator_one(self, namespace: str, action: str) -> bool:
        """Best-effort single-coordinator Trigger call (get_ready/start_operating/stop)."""
        clients = self._controller_coordinator_clients.get(namespace)
        if not clients or action not in clients:
            logger.warning(f"No controller coordinator client for {namespace!r}/{action!r}")
            return False
        resp = self._call_sync(clients[action], Trigger.Request())
        return bool(resp and resp.success)

    def recover_robot(
        self,
        namespace: str,
        *,
        controller_manager_namespace: str | None = None,
        robot_state_broadcaster: str = DEFAULT_ROBOT_STATE_BROADCASTER,
    ) -> dict[str, bool]:
        """Recover the FR3 after a reflex / hardware deactivation.

        franka_ros2 deactivates the hardware component to ``unconfigured`` on a
        reflex (e.g. ``joint_velocity_violation``). This re-activates it — the
        component's ``on_activate`` reconnects libfranka and runs
        ``automaticErrorRecovery``, clearing the latched reflex — then re-activates
        the state broadcasters so ``robot_state`` flows again. Best-effort per
        step. NOTE: it cannot clear a Desk-side **user-stop** or a dropped **FCI**
        connection (``Poco::Net::NetException``); those need a Desk re-enable or a
        franka-robot restart and will show up as a failed step here.

        Args:
            namespace: The ROS2 namespace of the arm to recover.
            controller_manager_namespace: The arm's controller_manager node namespace
                (``ArmUnit.controller_manager_namespace``). Defaults to the stock
                franka_ros2 per-arm layout ``/{namespace}/controller_manager``, which is
                what fr3_droid runs; a rig with ONE root controller_manager for several
                arms (fr3_mobile_duo) must pass its own.
            robot_state_broadcaster: The arm's franka_robot_state_broadcaster controller
                name (``ArmUnit.robot_state_broadcaster``). Defaults to the unprefixed
                stock name; a single-controller_manager rig prefixes it per arm.

        Returns a per-step status mapping.
        """
        if self.node is None:
            raise RuntimeError("ROS2 node not available")
        prefix = f"/{namespace}" if namespace else ""
        cm = controller_manager_namespace or f"{prefix}/controller_manager"
        hw_name = f"{namespace}_FrankaHardwareInterface"
        results: dict[str, bool] = {}

        # 1) hardware component -> active (reconnect + automaticErrorRecovery)
        hw_client = self._get_cm_client(f"{cm}/set_hardware_component_state", SetHardwareComponentState)
        hw_req = SetHardwareComponentState.Request()
        hw_req.name = hw_name
        hw_req.target_state = State(id=State.PRIMARY_STATE_ACTIVE, label="active")
        hw_resp = self._call_sync(hw_client, hw_req)
        results["hardware_active"] = bool(hw_resp and hw_resp.ok)

        # 2) re-activate the state broadcasters (franka_robot_state_broadcaster
        #    occasionally needs a second nudge — call it again, best-effort).
        #    joint_state_broadcaster is never per-arm prefixed: a single-CM rig runs one
        #    shared joint_state_broadcaster over the whole combined URDF.
        sw_client = self._get_cm_client(f"{cm}/switch_controller", SwitchController)
        sw_resp = self._switch_activate(sw_client, ["joint_state_broadcaster", robot_state_broadcaster])
        results["broadcasters_active"] = bool(sw_resp)
        self._switch_activate(sw_client, [robot_state_broadcaster])

        logger.info(f"recover_robot({namespace!r}) -> {results}")
        return results

    def _switch_activate(self, client: rclpy.client.Client, controllers: list[str]) -> bool:
        """Activate the given controllers (BEST_EFFORT, activate_asap)."""
        req = SwitchController.Request()
        req.activate_controllers = controllers
        req.deactivate_controllers = []
        req.strictness = SwitchController.Request.BEST_EFFORT
        req.activate_asap = True
        resp = self._call_sync(client, req)
        return bool(resp and resp.ok)

    def engage_gravity_comp(
        self,
        namespace: str,
        *,
        controller_manager_namespace: str | None = None,
        robot_state_broadcaster: str = DEFAULT_ROBOT_STATE_BROADCASTER,
    ) -> dict[str, object]:
        """Recover the arm, then put it in gravity-compensation (compliant) mode.

        Fast path: ask the controller coordinator to stop the operating controller
        and transition IDLE -> READY, which activates the
        ``gravity_compensation_controller``. If that fails (e.g. after a reflex
        deactivated hardware/state interfaces), fall back to hardware recovery and
        retry READY. The normal UI button path must not block on controller_manager
        recovery while the coordinator can switch cleanly.

        Args:
            namespace: The ROS2 namespace of the arm to make compliant.
            controller_manager_namespace: Forwarded to ``recover_robot`` on the fallback
                path (see there).
            robot_state_broadcaster: Forwarded to ``recover_robot`` on the fallback path.

        Returns ``{"stop": bool, "recover": {...}, "gravity_comp": bool}``.
        """
        stop_ok = self._trigger_coordinator_one(namespace, "stop")
        gravity_ok = self._trigger_coordinator_one(namespace, "get_ready")
        recover: dict[str, bool] = {}
        if not gravity_ok:
            recover = self.recover_robot(
                namespace,
                controller_manager_namespace=controller_manager_namespace,
                robot_state_broadcaster=robot_state_broadcaster,
            )
            self._trigger_coordinator_one(namespace, "stop")
            gravity_ok = self._trigger_coordinator_one(namespace, "get_ready")
        logger.info(f"engage_gravity_comp({namespace!r}) -> gravity_comp={gravity_ok}")
        return {"stop": stop_ok, "recover": recover, "gravity_comp": gravity_ok}
