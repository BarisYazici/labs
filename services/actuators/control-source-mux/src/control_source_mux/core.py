from dataclasses import dataclass, field
from typing import Optional, Sequence

import math


VALID_SOURCES = ("idle", "vr", "policy")


def _finite_vector(values: Sequence[float], length: int) -> Optional[tuple[float, ...]]:
    try:
        vector = tuple(float(value) for value in values)
    except (TypeError, ValueError):
        return None
    if len(vector) != length or not all(math.isfinite(value) for value in vector):
        return None
    return vector


def _finite_gripper(value: float) -> Optional[float]:
    try:
        command = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(command) or not 0.0 <= command <= 1.0:
        return None
    return command


@dataclass
class SourceState:
    arm: Optional[tuple[float, ...]] = None
    arm_received_at: Optional[float] = None
    arm_sequence: int = 0
    gripper: Optional[float] = None
    gripper_received_at: Optional[float] = None


@dataclass(frozen=True)
class MuxOutput:
    arm: Optional[tuple[float, ...]]
    gripper: Optional[float]
    active_source: str
    state: str
    reason: str


@dataclass
class ControlSourceMuxCore:
    max_source_age_s: float = 0.5
    minimum_hold_ticks: int = 3
    active_source: str = "idle"
    measured_q: Optional[tuple[float, ...]] = None
    sources: dict[str, SourceState] = field(
        default_factory=lambda: {"vr": SourceState(), "policy": SourceState()}
    )
    vr_engaged: Optional[bool] = None
    vr_engaged_received_at: Optional[float] = None
    last_emitted_gripper: Optional[float] = None
    _switch_hold_ticks_remaining: int = 0
    _switch_arm_sequence: int = 0

    def __post_init__(self):
        if self.max_source_age_s <= 0.0:
            raise ValueError("max_source_age_s must be positive")
        if self.minimum_hold_ticks < 3:
            raise ValueError("minimum_hold_ticks must be at least 3")
        if self.active_source not in VALID_SOURCES:
            raise ValueError(f"invalid active_source {self.active_source!r}")

    def update_measured_q(self, positions: Sequence[float]) -> bool:
        vector = _finite_vector(positions, 7)
        if vector is None:
            return False
        self.measured_q = vector
        return True

    def update_arm(self, source: str, positions: Sequence[float], now: float) -> bool:
        state = self._source(source)
        state.arm_sequence += 1
        state.arm_received_at = float(now)
        state.arm = _finite_vector(positions, 7)
        return state.arm is not None

    def update_gripper(self, source: str, value: float, now: float) -> bool:
        state = self._source(source)
        state.gripper_received_at = float(now)
        state.gripper = _finite_gripper(value)
        return state.gripper is not None

    def update_vr_engaged(self, engaged: bool, now: float):
        self.vr_engaged = bool(engaged)
        self.vr_engaged_received_at = float(now)

    def select(self, source: str, now: float) -> tuple[bool, str]:
        if source not in VALID_SOURCES:
            return False, f"active_source must be one of {VALID_SOURCES}"
        if source == self.active_source:
            return True, ""
        if source != "idle" and not self._arm_is_fresh(source, now):
            return False, f"{source} arm source is not fresh and valid"
        if source == "vr":
            if not self._vr_status_is_fresh(now):
                return False, "VR engaged status is not fresh"
            if self.vr_engaged:
                return False, "VR must be disengaged before selection"

        self.active_source = source
        self._switch_hold_ticks_remaining = self.minimum_hold_ticks
        self._switch_arm_sequence = (
            0 if source == "idle" else self.sources[source].arm_sequence
        )
        return True, ""

    def tick(self, now: float) -> MuxOutput:
        source = self.active_source
        if source == "idle":
            return self._hold_output("idle", "idle")

        state = self.sources[source]
        if self._switch_hold_ticks_remaining > 0:
            self._switch_hold_ticks_remaining -= 1
            return self._hold_output("switching", "minimum switch hold")
        if state.arm_sequence <= self._switch_arm_sequence:
            return self._hold_output("switching", "awaiting post-switch arm sample")
        if not self._arm_is_fresh(source, now):
            return MuxOutput(
                arm=self.measured_q,
                gripper=self._select_gripper(source, now),
                active_source=source,
                state="degraded",
                reason=f"{source} arm source stale or invalid",
            )

        gripper = self._select_gripper(source, now)
        return MuxOutput(
            arm=state.arm,
            gripper=gripper,
            active_source=source,
            state="active",
            reason="",
        )

    def _hold_output(self, state: str, reason: str) -> MuxOutput:
        return MuxOutput(
            arm=self.measured_q,
            gripper=self.last_emitted_gripper,
            active_source=self.active_source,
            state=state,
            reason=reason,
        )

    def _select_gripper(self, source: str, now: float) -> Optional[float]:
        state = self.sources[source]
        if (
            state.gripper is not None
            and state.gripper_received_at is not None
            and now - state.gripper_received_at <= self.max_source_age_s
        ):
            self.last_emitted_gripper = state.gripper
        return self.last_emitted_gripper

    def _arm_is_fresh(self, source: str, now: float) -> bool:
        state = self.sources[source]
        return (
            state.arm is not None
            and state.arm_received_at is not None
            and now - state.arm_received_at <= self.max_source_age_s
        )

    def _vr_status_is_fresh(self, now: float) -> bool:
        return (
            self.vr_engaged_received_at is not None
            and now - self.vr_engaged_received_at <= self.max_source_age_s
        )

    def _source(self, source: str) -> SourceState:
        if source not in self.sources:
            raise ValueError(f"unknown source {source!r}")
        return self.sources[source]
