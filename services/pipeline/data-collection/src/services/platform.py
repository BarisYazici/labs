"""Aggregate live per-unit state for a platform, isolating per-unit failures.

Each unit (arm, spine, base) is read through a small ``Protocol`` client. A client
call that raises is caught and turned into that unit's ``error`` string rather than
propagating — one broken ROS surface must never take down the rest of the payload.
"""

from __future__ import annotations

import threading
from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol

from models.platform import ArmStatus, BaseStatus, PlatformStatus, SpineStatus, StepResult, UnitActionResponse
from services.platform_registry import PlatformRegistry, UnknownUnitError

BASE_STALE_AFTER_S: float = 2.0
ENGAGE_STATE_TIMEOUT_S: float = 20.0

#: ``lifecycle_msgs/State`` label a ros2_control hardware component reports while it is
#: running its read/write cycle and exporting its command interfaces.
HARDWARE_ACTIVE_STATE: str = "active"

HARDWARE_STUCK_HINT: str = (
    "While the component is not active its command interfaces stay unavailable, so "
    'every controller activation fails with "command interface ... is not available". '
    "Check franka-robot's log: a Desk user-stop or a dropped FCI connection needs a "
    "Desk re-enable / a franka-robot restart, not a fault-reset."
)

SPINE_SPLIT_BRAIN_HINT: str = (
    "The spine's ROS services can hang while its REST API still answers "
    "(observed 2026-08-06) — check https://<SPINE_IP>/spine/api/state before "
    "concluding the spine is down."
)


class SpineNotDeclaredError(RuntimeError):
    """A spine action was requested on a deployment that declares no spine."""


@dataclass(frozen=True)
class SpineReading:
    """A raw read of the spine's state, as returned by its ROS get-state service."""

    state: str
    error_code: str
    error_description: str
    success: bool


@dataclass(frozen=True)
class SpineTransition:
    """The outcome of commanding the spine into a new state."""

    state: str
    success: bool
    message: str


class ArmClient(Protocol):
    """ROS surfaces for one arm's controller-coordinator and control-source mux."""

    def coordinator_state(self) -> str:
        """Return the arm's current controller-coordinator state name."""
        ...

    def trigger(self, action: str) -> None:
        """Invoke a controller-coordinator action, e.g. ``get_ready`` or ``stop``."""
        ...

    def wait_for_state(self, expected: set[str], timeout_s: float) -> None:
        """Block until the coordinator reaches one of ``expected`` or raise on timeout."""
        ...

    def get_active_source(self) -> str:
        """Return the control-source mux's currently active source."""
        ...

    def set_active_source(self, source: str) -> None:
        """Switch the control-source mux to ``source``."""
        ...

    def mux_status(self) -> str | None:
        """Return the control-source mux's free-form status text, if any."""
        ...

    def hardware_component_state(self) -> str:
        """Return the ``lifecycle_msgs/State`` label of this arm's hardware component."""
        ...

    def activate_hardware_component(self) -> None:
        """Drive this arm's hardware component to ``active``, raising if refused."""
        ...


class SpineClient(Protocol):
    """ROS surfaces for the lift spine."""

    def get_state(self) -> SpineReading:
        """Read the spine's current state over its ROS get-state service."""
        ...

    def get_position_m(self) -> float:
        """Read the spine's current position in meters."""
        ...

    def switch_on(self) -> SpineTransition:
        """Command the spine into the ``SwitchedOn`` state."""
        ...

    def fault_reset(self) -> SpineTransition:
        """Clear a fault and command the spine into the ``SwitchedOff`` state."""
        ...


class BaseClient(Protocol):
    """ROS surfaces for the mobile base's drive controller."""

    def last_twist_age_s(self) -> float | None:
        """Return seconds since the last ``cmd_vel_out`` message, if any."""
        ...

    def last_odom_age_s(self) -> float | None:
        """Return seconds since the last odometry message, if any."""
        ...


class PlatformService:
    """Aggregates live state for every unit a deployment's registry declares."""

    def __init__(  # noqa: PLR0913
        self,
        registry: PlatformRegistry,
        arm_clients: dict[str, ArmClient],
        spine_client: SpineClient | None = None,
        spine_error: str | None = None,
        base_client: BaseClient | None = None,
        base_stale_after_s: float = BASE_STALE_AFTER_S,
    ) -> None:
        """Store the registry and per-unit clients used to build ``status()``.

        ``spine_error`` covers a spine that the registry declares but whose ROS
        client could not be constructed (e.g. ``franka_spine_msgs`` missing from
        this image) -- distinct from ``registry.has_spine`` being ``False``, which
        means no spine was ever declared. When both a client and this error are
        absent, a declared-but-unreachable spine falls back to a generic message
        rather than silently reporting a healthy-looking status.
        """
        self._registry = registry
        self._arm_clients = arm_clients
        self._spine = spine_client
        self._spine_error = spine_error
        self._base = base_client
        self._base_stale_after_s = base_stale_after_s
        # One lock per declared arm (not one global lock): concurrent engage/stop
        # calls for the *same* arm must serialize (see engage_arm's docstring for
        # why), but left and right must not block on each other.
        self._arm_locks: dict[str, threading.Lock] = {arm.name: threading.Lock() for arm in registry.arms}
        # A single lock (not one per method): there is exactly one spine, so a
        # concurrent switch-on and fault-reset must serialize the same way a
        # concurrent engage/stop for one arm does (see engage_arm's docstring).
        # Status-poll reads (_spine_status) stay lock-free, same as today: they
        # are read-only and must never block on an in-flight action.
        self._spine_lock: threading.Lock = threading.Lock()

    def status(self) -> PlatformStatus:
        """Aggregate every declared unit's live state, isolating per-unit failures."""
        arms: dict[str, ArmStatus] = {}
        for unit in self._registry.arms:
            arms[unit.name] = self._arm_status(unit.name)
        return PlatformStatus(
            arms=arms,
            # A declared spine always reports a status block, even with no client
            # (see the constructor's ``spine_error`` docstring) -- only an
            # undeclared spine omits the block entirely.
            spine=self._spine_status() if self._registry.has_spine else None,
            base=self._base_status() if self._base is not None else None,
            inference_enabled=self._registry.inference_enabled,
        )

    def _arm_status(self, name: str) -> ArmStatus:
        client = self._arm_clients.get(name)
        if client is None:
            return ArmStatus(name=name, error=f"No ROS client for arm {name!r}")
        errors: list[str] = []
        state = "UNKNOWN"
        source = "unknown"
        status_text: str | None = None
        try:
            state = client.coordinator_state()
        except Exception as exc:
            errors.append(f"controller_coordinator/state: {exc}")
        try:
            source = client.get_active_source()
        except Exception as exc:
            errors.append(f"control_source_mux/active_source: {exc}")
        try:
            status_text = client.mux_status()
        except Exception as exc:
            errors.append(f"control_source_mux/status: {exc}")
        return ArmStatus(
            name=name,
            coordinator_state=state,
            mux_source=source,
            mux_status=status_text,
            error="; ".join(errors) or None,
        )

    def _spine_status(self) -> SpineStatus:
        client = self._spine
        if client is None:
            # Declared (registry.has_spine, or _spine_status wouldn't have been
            # called) but no client -- e.g. franka_spine_msgs missing from this
            # image (see build_platform_service). Surface it as a per-unit error,
            # not a crash and not a silently-omitted spine block.
            return SpineStatus(
                state="UNKNOWN",
                ros_reachable=False,
                error=self._spine_error or "spine client unavailable",
            )
        try:
            reading = client.get_state()
        except Exception as exc:
            return SpineStatus(
                state="UNKNOWN",
                ros_reachable=False,
                error=(
                    f"ROS services unreachable (get_state: {exc}). The spine REST API may "
                    "still be answering — check https://<SPINE_IP>/spine/api/state"
                ),
            )
        errors: list[str] = []
        if not reading.success:
            errors.append(f"spine REST call failed: {reading.error_description or reading.error_code}")
        position_mm: float | None = None
        try:
            position_mm = client.get_position_m() * 1000.0
        except Exception as exc:
            errors.append(f"get_position: {exc}")
        return SpineStatus(
            state=reading.state or "UNKNOWN",
            position_mm=position_mm,
            error_code=reading.error_code or None,
            error_description=reading.error_description or None,
            ros_reachable=True,
            error="; ".join(errors) or None,
        )

    def _base_status(self) -> BaseStatus:
        client = self._base
        assert client is not None  # noqa: S101 - guarded by the caller
        errors: list[str] = []
        twist_age: float | None = None
        odom_age: float | None = None
        try:
            twist_age = client.last_twist_age_s()
        except Exception as exc:
            errors.append(f"cmd_vel_out: {exc}")
        try:
            odom_age = client.last_odom_age_s()
        except Exception as exc:
            errors.append(f"odom: {exc}")
        ages = [age for age in (twist_age, odom_age) if age is not None]
        return BaseStatus(
            alive=bool(ages) and min(ages) < self._base_stale_after_s,
            last_twist_age_s=twist_age,
            last_odom_age_s=odom_age,
            error="; ".join(errors) or None,
        )

    def engage_arm(self, name: str) -> UnitActionResponse:
        """Run engage.sh's sequence for one arm, short-circuiting when already engaged.

        Steps: get_ready -> wait READY -> start_operating -> wait FOLLOWING -> mux=vr.
        An arm already FOLLOWING with the mux already on ``vr`` is a no-op success.
        An arm whose coordinator state cannot be read is an error, not a guess.

        Held under this arm's lock for the whole read-state -> sequence span: the
        coordinator rejects ``get_ready`` from any non-``IDLE`` state, so a second
        engage call that read the coordinator's state while a first call was
        mid-sequence could read a stale/transitional state and drive the coordinator
        through a spurious rejected step. Serializing per arm (not globally) means
        left and right never block on each other.

        Raises:
            UnknownUnitError: If ``name`` is not a declared arm.
        """
        client = self._client_for(name)
        with self._arm_locks[name]:
            state = self._safe_state(client)
            source = self._safe_source(client)
            if state == "UNKNOWN":
                # The coordinator rejects get_ready from any non-IDLE state (success=false,
                # no state change), so running the sequence blind reports the wrong cause.
                detail = f"{self._registry.arm(name).state_topic} has no readable value"
                return UnitActionResponse(
                    status="error",
                    unit=name,
                    message=(
                        f"Arm {name!r}: coordinator state unreadable ({detail}); "
                        "refusing to run the engage sequence blind"
                    ),
                    steps=[StepResult(step="read_state", ok=False, detail=detail)],
                )
            if state == "FOLLOWING" and source == "vr":
                return UnitActionResponse(
                    status="success",
                    unit=name,
                    message=f"Arm {name!r} is already FOLLOWING with the VR source selected",
                    steps=[StepResult(step="already_engaged", ok=True)],
                )
            sequence: list[tuple[str, Callable[[], None]]] = []
            if state != "FOLLOWING":
                if state not in ("READY", "SYNCING"):
                    sequence.append(("get_ready", lambda: client.trigger("get_ready")))
                    sequence.append(
                        ("wait_ready", lambda: client.wait_for_state({"READY"}, ENGAGE_STATE_TIMEOUT_S))
                    )
                sequence.append(("start_operating", lambda: client.trigger("start_operating")))
                sequence.append(
                    ("wait_following", lambda: client.wait_for_state({"FOLLOWING"}, ENGAGE_STATE_TIMEOUT_S))
                )
            sequence.append(("select_vr", lambda: client.set_active_source("vr")))
            return self._run_sequence(name, sequence, success_message=f"Arm {name!r} engaged on the VR source")

    def stop_arm(self, name: str) -> UnitActionResponse:
        """Call ``/<name>/controller_coordinator/stop`` for one arm.

        Held under the same per-arm lock as ``engage_arm`` so a stop can never
        interleave with a concurrent engage of the same arm.
        """
        client = self._client_for(name)
        with self._arm_locks[name]:
            return self._run_sequence(
                name,
                [("stop", lambda: client.trigger("stop"))],
                success_message=f"Arm {name!r} stopped",
            )

    def fault_reset_arm(self, name: str) -> UnitActionResponse:
        """Per-arm equivalent of fault_reset.sh's arm block, folding in engage.

        ``stop`` -> ``get_ready`` -> ``start_operating`` re-activates the joint
        follower controller and clears its latched FAULT_HOLD; the mux is then put
        back on ``vr``. Never short-circuits on state: a latched FAULT_HOLD is not
        visible in the coordinator state, so the cycle always runs.

        ``activate_hardware`` runs *first*, before ``stop``, when the rig declares a
        hardware component name. A libfranka reflex (``joint_velocity_violation``,
        ``communication_constraints_violation``) makes ``FrankaHardwareInterface::read``
        return ERROR, which makes the controller_manager deactivate the whole hardware
        component and pause its async thread. Its command interfaces then stop being
        exported, so *every* controller switch below fails ("command interface
        'left_fr3v2_joint1/effort' is not available") no matter how often it is retried
        — nothing in the coordinator path reactivates a hardware component. Re-activating
        it is enough on its own: ``on_deactivate`` only drops libfranka's *active
        control* (``Robot::stopRobot``), keeping the ``franka::Robot`` connection and
        loaded model, and the reflex itself is cleared by ``automaticErrorRecovery()``
        inside ``Robot::initialize*Interface()`` when the first controller's
        ``perform_command_mode_switch`` restarts control.

        Held under the same per-arm lock as ``engage_arm``/``stop_arm`` for the
        whole sequence span, for the same reason: the coordinator rejects actions
        from unexpected states, so a concurrent call for the same arm must not
        interleave with this one.

        Raises:
            UnknownUnitError: If ``name`` is not a declared arm.
        """
        client = self._client_for(name)
        component = self._registry.arm(name).hardware_component
        with self._arm_locks[name]:
            steps: list[tuple[str, Callable[[], None]]] = []
            if component:
                steps.append(
                    ("activate_hardware", lambda: self._ensure_hardware_active(client, component))
                )
            steps += [
                ("stop", lambda: client.trigger("stop")),
                ("get_ready", lambda: client.trigger("get_ready")),
                ("wait_ready", lambda: client.wait_for_state({"READY"}, ENGAGE_STATE_TIMEOUT_S)),
                ("start_operating", lambda: client.trigger("start_operating")),
                ("wait_following", lambda: client.wait_for_state({"FOLLOWING"}, ENGAGE_STATE_TIMEOUT_S)),
                ("select_vr", lambda: client.set_active_source("vr")),
            ]
            return self._run_sequence(name, steps, success_message=f"Arm {name!r} fault-reset and re-engaged")

    def _ensure_hardware_active(self, client: ArmClient, component: str) -> None:
        """Re-activate ``component`` if the controller_manager deactivated it.

        Idempotent: an already-``active`` component issues no
        ``set_hardware_component_state`` call at all, so the normal fault-reset of a
        healthy arm does not needlessly cycle the hardware (and does not risk a
        transient interface drop under the operator).

        Reads the state back after activating rather than trusting ``ok``: the point
        of the step is that the command interfaces are exported again, and a component
        that reports success but lands somewhere other than ``active`` must fail this
        step loudly instead of handing the next step an interface that still isn't
        there.

        Raises:
            RuntimeError: If the state cannot be read, activation is refused, or the
                component is still not ``active`` afterwards. ``_run_sequence`` turns
                that into a named failing step for the operator — never a silent retry.
        """
        state = client.hardware_component_state()
        if state == HARDWARE_ACTIVE_STATE:
            return
        try:
            client.activate_hardware_component()
        except Exception as exc:
            raise RuntimeError(
                f"could not activate hardware component {component!r} (it is {state!r}): {exc}. "
                f"{HARDWARE_STUCK_HINT}"
            ) from exc
        state = client.hardware_component_state()
        if state != HARDWARE_ACTIVE_STATE:
            raise RuntimeError(
                f"hardware component {component!r} is still {state!r} after activating it. "
                f"{HARDWARE_STUCK_HINT}"
            )

    def _require_spine(self) -> SpineClient:
        if self._spine is None:
            if self._registry.has_spine:
                raise SpineNotDeclaredError(
                    f"Spine is declared but unavailable: {self._spine_error or 'no client'}"
                )
            raise SpineNotDeclaredError("This deployment declares no spine unit")
        return self._spine

    def spine_switch_on(self) -> UnitActionResponse:
        """Call ``/franka_spine_node/switch_on``.

        Held under ``_spine_lock`` for the whole call span: there is exactly one
        spine, so a switch-on that races a concurrent fault-reset must not
        interleave SpineClient calls on it (mirrors ``engage_arm``'s per-arm lock
        rationale, collapsed to a single lock since there is only one spine).

        Raises:
            SpineNotDeclaredError: If this deployment declares no spine.
        """
        client = self._require_spine()
        transitions: dict[str, SpineTransition] = {}

        def _switch_on() -> None:
            transition = client.switch_on()
            transitions["switch_on"] = transition
            if not transition.success:
                raise RuntimeError(transition.message or "switch_on rejected")

        with self._spine_lock:
            result = self._run_sequence(
                "spine", [("switch_on", _switch_on)], success_message="Spine switched on"
            )
            return self._decorate_spine_result(result, transitions.get("switch_on"))

    def spine_fault_reset(self) -> UnitActionResponse:
        """Clear a spine fault: fault_reset -> switch_on -> get_state confirmation.

        Held under ``_spine_lock`` for the whole call span, for the same reason
        as ``spine_switch_on``: a concurrent switch-on for the one spine must not
        interleave with this sequence.

        Raises:
            SpineNotDeclaredError: If this deployment declares no spine.
        """
        client = self._require_spine()
        observed: dict[str, str] = {}

        def _fault_reset() -> None:
            transition = client.fault_reset()
            observed["fault_reset"] = transition.state
            if not transition.success:
                raise RuntimeError(transition.message or "fault_reset rejected")

        def _switch_on() -> None:
            transition = client.switch_on()
            observed["switch_on"] = transition.state
            if not transition.success:
                raise RuntimeError(transition.message or "switch_on rejected")

        def _get_state() -> None:
            observed["state"] = client.get_state().state

        with self._spine_lock:
            result = self._run_sequence(
                "spine",
                [("fault_reset", _fault_reset), ("switch_on", _switch_on), ("get_state", _get_state)],
                success_message="Spine fault cleared",
            )
            if result.status == "success":
                result.message = f"Spine fault cleared; state is {observed.get('state', 'UNKNOWN')}"
                return result
            result.message = f"{result.message}. {SPINE_SPLIT_BRAIN_HINT}"
            return result

    def _decorate_spine_result(
        self, result: UnitActionResponse, transition: SpineTransition | None
    ) -> UnitActionResponse:
        """Append the observed spine state on success, the split-brain hint on failure."""
        if result.status == "success" and transition is not None:
            result.message = f"{result.message}; state is {transition.state}"
        elif result.status != "success":
            result.message = f"{result.message}. {SPINE_SPLIT_BRAIN_HINT}"
        return result

    def _run_sequence(
        self, unit: str, steps: list[tuple[str, Callable[[], None]]], success_message: str
    ) -> UnitActionResponse:
        """Run steps in order, stopping at the first failure and naming it."""
        results: list[StepResult] = []
        for step_name, action in steps:
            try:
                action()
            except Exception as exc:
                results.append(StepResult(step=step_name, ok=False, detail=str(exc)))
                return UnitActionResponse(
                    status="error",
                    unit=unit,
                    message=f"{unit}: step {step_name!r} failed: {exc}",
                    steps=results,
                )
            results.append(StepResult(step=step_name, ok=True))
        return UnitActionResponse(status="success", unit=unit, message=success_message, steps=results)

    def _client_for(self, name: str) -> ArmClient:
        self._registry.arm(name)  # raises UnknownUnitError for undeclared arms
        client = self._arm_clients.get(name)
        if client is None:
            raise UnknownUnitError(f"No ROS client for arm {name!r}")
        return client

    def _safe_state(self, client: ArmClient) -> str:
        try:
            return client.coordinator_state()
        except Exception:
            return "UNKNOWN"

    def _safe_source(self, client: ArmClient) -> str:
        try:
            return client.get_active_source()
        except Exception:
            return "unknown"
