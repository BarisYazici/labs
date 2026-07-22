"""Pure Quest UI-navigation input handling.

The control timer calls this at 15 Hz, so it intentionally only performs small
in-memory state transitions; callers provide a monotonic timestamp.
"""

from dataclasses import dataclass
import math
from typing import Optional, Tuple


UI_EVENTS = frozenset(("left", "right", "up", "down", "activate"))


@dataclass
class QuestUIEventRepeater:
    """Convert a right joystick and A button into discrete UI events."""

    deadzone: float = 0.65
    initial_repeat_delay: float = 0.35
    repeat_interval: float = 0.15
    _held_direction: Optional[str] = None
    _next_repeat_at: Optional[float] = None
    _last_activate_pressed: bool = False

    def update(
        self, right_joystick: Tuple[float, float], activate_pressed: bool, now: float
    ) -> Tuple[str, ...]:
        """Return events due at *now*, emitting direction on edge and hold repeat."""
        direction = self._direction(right_joystick)
        events = []

        if direction is None:
            self._held_direction = None
            self._next_repeat_at = None
        elif direction != self._held_direction:
            events.append(direction)
            self._held_direction = direction
            self._next_repeat_at = now + self.initial_repeat_delay
        elif self._next_repeat_at is not None and now >= self._next_repeat_at:
            events.append(direction)
            # Schedule from the current tick so a delayed control tick never
            # catches up by publishing a burst of stale navigation events.
            self._next_repeat_at = now + self.repeat_interval

        if activate_pressed and not self._last_activate_pressed:
            events.append("activate")
        self._last_activate_pressed = activate_pressed
        return tuple(events)

    def _direction(self, right_joystick: Tuple[float, float]) -> Optional[str]:
        """Choose the dominant axis outside the joystick deadzone."""
        try:
            x, y = float(right_joystick[0]), float(right_joystick[1])
        except (IndexError, TypeError, ValueError):
            return None
        if not math.isfinite(x) or not math.isfinite(y):
            return None

        if abs(x) < self.deadzone and abs(y) < self.deadzone:
            return None
        if abs(x) >= abs(y):
            return "right" if x >= self.deadzone else "left"
        return "up" if y >= self.deadzone else "down"
