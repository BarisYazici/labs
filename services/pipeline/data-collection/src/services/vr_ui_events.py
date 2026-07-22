"""Thread-safe storage for VR UI navigation events."""

from __future__ import annotations

import threading
from collections import deque
from typing import cast

from models.vr_ui_event import UiEvent, UiEventName

VALID_UI_EVENTS: frozenset[UiEventName] = frozenset({"left", "right", "up", "down", "activate"})


class UiEventService:
    """Assign sequences and retain a bounded backlog of valid UI events."""

    def __init__(self, backlog_size: int = 64) -> None:
        """Create an empty UI event backlog."""
        if backlog_size < 1:
            raise ValueError("backlog_size must be positive")
        self._events: deque[UiEvent] = deque(maxlen=backlog_size)
        self._lock = threading.Lock()
        self._condition = threading.Condition(self._lock)
        self._next_sequence = 1

    def ingest(self, event: str) -> UiEvent | None:
        """Store a valid event and return it, or ignore an unsupported event."""
        if event not in VALID_UI_EVENTS:
            return None

        with self._condition:
            ui_event = UiEvent(sequence=self._next_sequence, event=cast(UiEventName, event))
            self._next_sequence += 1
            self._events.append(ui_event)
            self._condition.notify_all()
            return ui_event

    def events_after(self, sequence: int) -> list[UiEvent]:
        """Return a consistent snapshot of retained events newer than ``sequence``."""
        with self._lock:
            return [event for event in self._events if event.sequence > sequence]

    def wait_for_events(self, sequence: int, timeout_s: float) -> list[UiEvent]:
        """Wait for a newer event, avoiding high-frequency HTTP polling."""
        with self._condition:
            self._condition.wait_for(
                lambda: bool(self._events and self._events[-1].sequence > sequence),
                timeout=max(0.0, timeout_s),
            )
            return [event for event in self._events if event.sequence > sequence]
