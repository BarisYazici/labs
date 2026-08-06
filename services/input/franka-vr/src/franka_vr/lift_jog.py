"""ROS-free spine-lift jog state machine for the fr3_mobile_duo stack.

franka_spine_server exposes ONLY an absolute-position action
(franka_spine_msgs/action/MoveAbsolute, position in METRES) and it REJECTS a new
goal while a motion is in progress. A continuous stick jog therefore has to be:

    issue one short lookahead goal -> wait for it -> issue the next
    release or reverse -> cancel (which calls halt_motion() upstream)

All of that decision logic lives here, free of rclpy, so it can be unit tested.
The node (vr_teleop_node.py) only translates the returned LiftCommand into an
action call.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class LiftCommand:
    """What the node should do this tick.

    kind == "goal"   -> send MoveAbsolute(position=position, velocity=velocity, ...)
    kind == "cancel" -> cancel the in-flight goal (upstream halts the motion)
    kind == "none"   -> do nothing
    """

    kind: str
    position: float = 0.0   # metres
    velocity: float = 0.0   # m/s


NO_COMMAND = LiftCommand('none', 0.0, 0.0)
CANCEL_COMMAND = LiftCommand('cancel', 0.0, 0.0)


def _shape(value, deadzone: float) -> float:
    """Deadzone + rescale, returning 0.0 for anything unusable."""
    try:
        v = float(value)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(v):
        return 0.0
    v = max(-1.0, min(1.0, v))
    magnitude = abs(v)
    if magnitude < deadzone or deadzone >= 1.0:
        return 0.0
    return math.copysign((magnitude - deadzone) / (1.0 - deadzone), v)


class LiftJogController:
    """Left-stick-Y -> incremental MoveAbsolute goals, with cancel on release/reversal."""

    def __init__(
        self,
        deadzone: float = 0.3,
        #  One jog step. With velocity 0.05 m/s and accel/decel 0.2 m/s^2 a 0.05 m
        #  trapezoid takes ~1.25 s (0.25 s ramp up, 0.75 s cruise, 0.25 s ramp down),
        #  so the jog advances ~0.04 m/s while the stick is held. command_period_s is
        #  NOT the binding rate -- the goal's own duration is, because the server
        #  rejects a new goal until the current one finishes.
        lookahead_m: float = 0.05,
        min_velocity: float = 0.005,
        max_velocity: float = 0.05,
        min_position_m: float = 0.0,
        max_position_m: float = 0.5,
        command_period_s: float = 0.2,
    ) -> None:
        if not 0.0 <= deadzone < 1.0:
            raise ValueError('deadzone must be in [0.0, 1.0)')
        if not (math.isfinite(lookahead_m) and lookahead_m > 0.0):
            raise ValueError('lookahead_m must be finite and positive')
        if not (0.0 < min_velocity <= max_velocity):
            raise ValueError('require 0 < min_velocity <= max_velocity')
        if not min_position_m < max_position_m:
            raise ValueError('require min_position_m < max_position_m')
        if command_period_s < 0.0:
            raise ValueError('command_period_s must be >= 0')

        self._deadzone = deadzone
        self._lookahead_m = lookahead_m
        self._min_velocity = min_velocity
        self._max_velocity = max_velocity
        self._min_position_m = min_position_m
        self._max_position_m = max_position_m
        self._command_period_s = command_period_s

        self._direction = 0
        self._last_goal_at = -math.inf

    def reset(self) -> None:
        self._direction = 0
        self._last_goal_at = -math.inf

    def update(self, axis, current_position, goal_active: bool, enabled: bool, now: float):
        deflection = _shape(axis, self._deadzone)
        direction = 0 if deflection == 0.0 else (1 if deflection > 0.0 else -1)

        #  Gate: outside the operating state, or a stale Quest link. Cancel first,
        #  then forget the ramp so a re-enable starts clean.
        if not enabled:
            self.reset()
            return CANCEL_COMMAND if goal_active else NO_COMMAND

        #  Released.
        if direction == 0:
            self._direction = 0
            return CANCEL_COMMAND if goal_active else NO_COMMAND

        #  Reversed while a goal is running -> stop it; the next tick (once the
        #  cancel has landed and goal_active is False) issues the opposite goal.
        if goal_active and self._direction != 0 and direction != self._direction:
            self._direction = direction
            self._last_goal_at = -math.inf
            return CANCEL_COMMAND

        self._direction = direction

        #  A goal is already running in this direction: upstream would reject a new
        #  one, so simply wait for it.
        if goal_active:
            return NO_COMMAND

        if current_position is None:
            return NO_COMMAND
        try:
            position = float(current_position)
        except (TypeError, ValueError):
            return NO_COMMAND
        if not math.isfinite(position):
            return NO_COMMAND

        if now - self._last_goal_at < self._command_period_s:
            return NO_COMMAND

        target = position + direction * self._lookahead_m
        target = max(self._min_position_m, min(self._max_position_m, target))
        if abs(target - position) < 1e-6:
            #  Already at the soft limit in this direction.
            return NO_COMMAND

        velocity = self._min_velocity + abs(deflection) * (self._max_velocity - self._min_velocity)
        self._last_goal_at = now
        return LiftCommand('goal', target, velocity)
