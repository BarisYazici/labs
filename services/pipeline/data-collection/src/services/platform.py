"""Aggregate live per-unit state for a platform, isolating per-unit failures.

Each unit (arm, spine, base) is read through a small ``Protocol`` client. A client
call that raises is caught and turned into that unit's ``error`` string rather than
propagating — one broken ROS surface must never take down the rest of the payload.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from models.platform import ArmStatus, BaseStatus, PlatformStatus, SpineStatus
from services.platform_registry import PlatformRegistry

BASE_STALE_AFTER_S: float = 2.0
ENGAGE_STATE_TIMEOUT_S: float = 20.0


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

    def __init__(
        self,
        registry: PlatformRegistry,
        arm_clients: dict[str, ArmClient],
        spine_client: SpineClient | None = None,
        base_client: BaseClient | None = None,
        base_stale_after_s: float = BASE_STALE_AFTER_S,
    ) -> None:
        """Store the registry and per-unit clients used to build ``status()``."""
        self._registry = registry
        self._arm_clients = arm_clients
        self._spine = spine_client
        self._base = base_client
        self._base_stale_after_s = base_stale_after_s

    def status(self) -> PlatformStatus:
        """Aggregate every declared unit's live state, isolating per-unit failures."""
        arms: dict[str, ArmStatus] = {}
        for unit in self._registry.arms:
            arms[unit.name] = self._arm_status(unit.name)
        return PlatformStatus(
            arms=arms,
            spine=self._spine_status() if self._spine is not None else None,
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
        assert client is not None  # noqa: S101 - guarded by the caller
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
