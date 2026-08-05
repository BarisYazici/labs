"""ROS-free stick -> TMR base twist mapping for the fr3_mobile_duo stack.

Drone-style layout (spec section 1): right stick = translation, left stick X = yaw.
Kept free of rclpy so it is unit-testable on a bare interpreter, like ui_events.py.

Frames
------
Quest stick: (x, y) in [-1, 1]; +x is RIGHT, +y is FORWARD (away from the operator).
ROS body frame on the TMR: +x forward, +y LEFT, +z up, +wz counter-clockwise.
Hence the sign constants below -- they are the whole reason this module exists as a
separate, tested unit.
"""
from dataclasses import dataclass
import math

#  Stick axis -> body axis, including the frame sign flip. Do not "simplify" these.
VX_FROM_RIGHT_STICK_Y = 1.0    # push forward  -> drive forward   (+x)
VY_FROM_RIGHT_STICK_X = -1.0   # push right    -> strafe right    (-y, because +y is LEFT)
WZ_FROM_LEFT_STICK_X = -1.0    # push right    -> turn right      (-wz, because +wz is CCW)

#  Largest dt the slew limiter will integrate. A stalled tick (GC pause, adb hiccup)
#  must not license a single unbounded acceleration step.
MAX_SLEW_DT_S = 0.5

#  How old a coordinator ~/state message may be before the gate treats it as gone.
#  The coordinator publishes at monitor_rate_hz (10 Hz) with TRANSIENT_LOCAL durability,
#  so its LAST message stays readable forever after the node dies -- without this
#  age-out, killing the coordinator would leave the base permanently drivable.
GATE_MAX_AGE_S = 1.0

#  The single coordinator state that means "the operator is driving this stack".
OPERATING_STATE = 'FOLLOWING'


def gate_open(states, now: float, max_age_s: float = GATE_MAX_AGE_S) -> bool:
    """Is the base/lift allowed to move?

    ``states`` is an iterable of ``(state_string, received_monotonic)`` pairs, one per
    configured controller_coordinator ~/state topic.

    SAFETY -- this is ``all()``, not ``any()``. With two arms under ONE controller
    manager, an arm that dropped to FAULT_HOLD or READY means part of the platform is
    no longer under control; driving the base then moves a faulted arm through the
    world. Both coordinators must say FOLLOWING, and both messages must be fresh.

    An EMPTY iterable means no gate topic is configured at all, which is only used for
    the phase-1 base-only bring-up (no coordinator exists yet) and returns True.
    """
    entries = list(states)
    if not entries:
        return True
    for state, received in entries:
        if state != OPERATING_STATE:
            return False
        try:
            age = now - float(received)
        except (TypeError, ValueError):
            return False
        if not math.isfinite(age) or age < 0.0 or age > max_age_s:
            return False
    return True


def worst_stick_age_s(vr_infos, now: float) -> float:
    """Largest age across every Quest reader feeding the sticks.

    ``vr_infos`` is an iterable of ``VRPolicy.get_info()`` dicts. Each carries
    ``controller_on`` (the reader thread clears it when the Quest stops producing
    frames) and ``stamp`` (``time.monotonic()`` of that reader's last successful read).

    DECISION: if ANY hand's source is stale, the whole stick input is stale -- the
    caller zeroes the base twist AND halts the lift jog. A half-live Quest link is not
    a state in which the platform should keep moving, and the two sticks are physically
    one device.
    """
    infos = list(vr_infos)
    if not infos:
        return math.inf
    worst = 0.0
    for info in infos:
        if not bool(info.get('controller_on', False)):
            return math.inf
        try:
            stamp = float(info.get('stamp'))
        except (TypeError, ValueError):
            return math.inf
        if not math.isfinite(stamp) or stamp <= 0.0:
            return math.inf
        age = now - stamp
        if not math.isfinite(age) or age < 0.0:
            return math.inf
        worst = max(worst, age)
    return worst


@dataclass(frozen=True)
class BaseTwist:
    """Body-frame base command. vx/vy in m/s, wz in rad/s."""

    vx: float
    vy: float
    wz: float


def _axis(value) -> float:
    """One finite stick axis in [-1, 1]; anything unusable raises ValueError."""
    v = float(value)
    if not math.isfinite(v):
        raise ValueError('non-finite stick axis')
    return max(-1.0, min(1.0, v))


def _stick(reading) -> tuple[float, float]:
    """(x, y) from a Quest stick tuple; raises ValueError on anything unusable."""
    if reading is None:
        raise ValueError('missing stick reading')
    return _axis(reading[0]), _axis(reading[1])


def _shape(value: float, deadzone: float) -> float:
    """Deadzone + rescale so the usable range maps onto the full [-1, 1]."""
    magnitude = abs(value)
    if magnitude < deadzone:
        return 0.0
    if deadzone >= 1.0:
        return 0.0
    return math.copysign((magnitude - deadzone) / (1.0 - deadzone), value)


def _slew(current: float, target: float, step: float) -> float:
    if step <= 0.0:
        return current
    if target > current:
        return min(target, current + step)
    return max(target, current - step)


class BaseTwistMapper:
    """Stateful stick -> twist mapper: deadzone, scale, slew limit, watchdog.

    ``update`` is called once per franka-vr tick (15 Hz) and ALWAYS returns a
    twist to publish -- zero when disabled or when the Quest link is stale, so the
    SwerveDriveController's own cmd_vel timeout is a second line of defence rather
    than the primary stop.
    """

    def __init__(
        self,
        deadzone: float = 0.3,
        max_vx: float = 0.3,
        max_vy: float = 0.3,
        max_wz: float = 0.5,
        accel_limit_linear: float = 0.5,
        accel_limit_angular: float = 1.0,
        input_timeout_s: float = 0.3,
    ) -> None:
        if not 0.0 <= deadzone < 1.0:
            raise ValueError('deadzone must be in [0.0, 1.0)')
        for name, value in (
            ('max_vx', max_vx), ('max_vy', max_vy), ('max_wz', max_wz),
            ('accel_limit_linear', accel_limit_linear),
            ('accel_limit_angular', accel_limit_angular),
            ('input_timeout_s', input_timeout_s),
        ):
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name} must be finite and positive')

        self._deadzone = deadzone
        self._max_vx = max_vx
        self._max_vy = max_vy
        self._max_wz = max_wz
        self._accel_linear = accel_limit_linear
        self._accel_angular = accel_limit_angular
        self._input_timeout_s = input_timeout_s

        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._last_time: float | None = None

    def reset(self) -> None:
        """Forget the ramp so a re-enable starts from standstill."""
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0

    def update(self, right_js, left_js, enabled: bool, input_age_s: float, now: float) -> BaseTwist:
        dt = 0.0
        if self._last_time is not None:
            dt = max(0.0, min(MAX_SLEW_DT_S, now - self._last_time))
        self._last_time = now

        if not enabled or not math.isfinite(input_age_s) or input_age_s > self._input_timeout_s:
            self.reset()
            return BaseTwist(0.0, 0.0, 0.0)

        try:
            right_x, right_y = _stick(right_js)
            left_x, _left_y = _stick(left_js)
        except (IndexError, TypeError, ValueError):
            self.reset()
            return BaseTwist(0.0, 0.0, 0.0)

        target_vx = VX_FROM_RIGHT_STICK_Y * self._max_vx * _shape(right_y, self._deadzone)
        target_vy = VY_FROM_RIGHT_STICK_X * self._max_vy * _shape(right_x, self._deadzone)
        target_wz = WZ_FROM_LEFT_STICK_X * self._max_wz * _shape(left_x, self._deadzone)

        linear_step = self._accel_linear * dt
        angular_step = self._accel_angular * dt
        self._vx = _slew(self._vx, target_vx, linear_step)
        self._vy = _slew(self._vy, target_vy, linear_step)
        self._wz = _slew(self._wz, target_wz, angular_step)

        return BaseTwist(self._vx, self._vy, self._wz)
