"""In-process ``TransportClient`` stub -- no network. This is what the node tests
and CI run against (the GPU server is not runnable in labs CI).

Default behaviour: echo the observation's pose as a single-step ``(1, 7)`` action
(``state7`` copied through, gripper passthrough). A canned action array can be
supplied instead. All calls are recorded for assertions.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .base import Observation, TransportClient


@dataclass
class FakeTransport(TransportClient):
    """Fully in-process transport for tests.

    Args:
        canned: if given, ``predict`` always returns this ``(N, 7)`` float32 array
            (copied). If ``None`` (default), ``predict`` echoes ``obs.state7`` as a
            ``(1, 7)`` action.

    Recorded state:
        predict_calls: list of every :class:`Observation` passed to ``predict``.
        reset_calls / close_calls: counters.
    """

    canned: np.ndarray | None = None
    predict_calls: list = field(default_factory=list)
    reset_calls: int = 0
    close_calls: int = 0

    def __post_init__(self) -> None:
        if self.canned is not None:
            arr = np.ascontiguousarray(self.canned, dtype=np.float32)
            if arr.ndim == 1:
                arr = arr.reshape(1, -1)
            if arr.ndim != 2 or arr.shape[1] != 7:
                raise ValueError(f"canned must be (N,7), got {arr.shape}")
            self.canned = arr

    def predict(self, obs: Observation) -> np.ndarray:
        self.predict_calls.append(obs)
        if self.canned is not None:
            return self.canned.copy()
        # Echo the pose (incl. gripper passthrough) as a single-step chunk.
        state = np.ascontiguousarray(obs.state7, dtype=np.float32).reshape(-1)
        return state.reshape(1, 7).copy()

    def reset(self) -> None:
        self.reset_calls += 1

    def close(self) -> None:
        self.close_calls += 1
