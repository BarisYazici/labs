"""Action-chunk buffer + cadence policy for franka-policy.

The remote ACT server returns an action *chunk* (N, 7) per `predict()` call; the
15 Hz control tick consumes those rows one-per-step. This buffer decouples the
two: the inference worker `push()`es a fresh chunk, the tick `pop()`s the next
action. Pure Python (no ROS/numpy-runtime beyond ndarrays) so it is fully
unit-testable without a robot or GPU.

Cadence (design §6) is expressed entirely through `should_refill(threshold)`:
  * chunked_async (default): threshold = refill_threshold (e.g. 0.5) -> the
    worker re-infers once the buffer drains BELOW that fraction of the horizon.
  * per_step: threshold = 1.0 -> any consumed action drops the fill below full,
    so the worker re-infers every tick (faithful to DROID temporal-ensembling).
Both use the same code path; only the threshold differs.
"""
import threading

import numpy as np


class ChunkBuffer:
    def __init__(self, action_dim=7):
        # A single lock makes push (inference worker thread) / pop (control tick
        # thread) safe under the MultiThreadedExecutor without the caller caring.
        self._lock = threading.Lock()
        # Expected action width: 7 (euler) or 10 (rot6d). Default 7 keeps the
        # legacy callers/tests unchanged; the node passes cfg.state_dim.
        self._action_dim = int(action_dim)
        self._actions = None   # (N, action_dim) float32, or None when empty
        self._cursor = 0       # index of the next action to pop
        self._horizon = 0      # N of the current chunk (0 == never filled / cleared)

    def push(self, actions):
        """Replace the buffer with a fresh (N, action_dim) chunk and reset the cursor.

        v1 cadence is replace-on-overlap (design §6 / §11): a new chunk supersedes
        whatever is left of the old one. The slot for an RTC-style blend lives here.
        """
        a = np.asarray(actions, dtype=np.float32)
        if a.ndim != 2 or a.shape[1] != self._action_dim:
            raise ValueError(
                f"action chunk must be (N, {self._action_dim}), got shape {a.shape}")
        with self._lock:
            self._actions = a
            self._cursor = 0
            self._horizon = a.shape[0]

    def pop(self):
        """Return the next (action_dim,) action as a COPY, or None on underrun.

        None is the tick's signal to HOLD (republish measured q) — never a crash.
        A copy (not a view) is returned so the caller mutating it can't corrupt
        the stored chunk.
        """
        with self._lock:
            if self._actions is None or self._cursor >= self._actions.shape[0]:
                return None
            row = self._actions[self._cursor].copy()
            self._cursor += 1
            return row

    def fill_fraction(self):
        """Remaining actions / horizon, in [0, 1]. 0.0 when empty/cleared."""
        with self._lock:
            if self._horizon == 0:
                return 0.0
            remaining = self._actions.shape[0] - self._cursor
            return remaining / self._horizon

    def should_refill(self, threshold):
        """True when the buffer has drained BELOW `threshold` (strict) -> re-infer.

        Strict `<` so that at the default 0.5 an exactly-half buffer is not yet
        refilled, and at per_step's 1.0 a just-filled buffer (fraction 1.0) does
        not immediately re-trigger. An empty buffer (0.0) always returns True.
        """
        return self.fill_fraction() < threshold

    def clear(self):
        """Drop the current chunk (called on start()/stop() so a fresh episode
        never replays stale actions). After clear the tick HOLDs until refilled."""
        with self._lock:
            self._actions = None
            self._cursor = 0
            self._horizon = 0
