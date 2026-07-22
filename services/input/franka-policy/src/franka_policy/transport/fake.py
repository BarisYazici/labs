"""In-process ``TransportClient`` stub -- no network. This is what the node tests
and CI run against (the GPU server is not runnable in labs CI).

Default behaviour: echo the observation's contract-native state as a single-step
action. A canned action array can be supplied instead. All calls are recorded
for assertions.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .base import Observation, ServerMetadata, TransportClient


@dataclass
class FakeTransport(TransportClient):
    """Fully in-process transport for tests.

    Args:
        canned: if given, ``predict`` always returns this float32 array (copied).
            If ``None`` (default), ``predict`` echoes ``obs.state`` as one row.

    Recorded state:
        predict_calls: list of every :class:`Observation` passed to ``predict``.
        reset_calls / close_calls: counters.
    """

    canned: np.ndarray | None = None
    metadata_value: ServerMetadata | None = None
    contract_name: str = "droid_ft5"
    state_dim: int = 10
    action_dim: int = 10
    checkpoint_identity: str = "fake://deterministic"
    predict_calls: list = field(default_factory=list)
    metadata_calls: int = 0
    reset_calls: int = 0
    close_calls: int = 0

    def __post_init__(self) -> None:
        if self.metadata_value is None:
            self.metadata_value = ServerMetadata(
                protocol_version=1,
                contract_name=self.contract_name,
                state_dim=int(self.state_dim),
                action_dim=int(self.action_dim),
                checkpoint_identity=self.checkpoint_identity,
            )
        if self.canned is not None:
            arr = np.ascontiguousarray(self.canned, dtype=np.float32)
            self.canned = arr

    def metadata(self) -> ServerMetadata:
        self.metadata_calls += 1
        return self.metadata_value

    def predict(self, obs: Observation) -> np.ndarray:
        self.predict_calls.append(obs)
        if self.canned is not None:
            return self.canned.copy()
        # Echo the pose (incl. gripper passthrough) as a single-step chunk.
        state = np.ascontiguousarray(obs.state, dtype=np.float32).reshape(-1)
        return state.reshape(1, -1).copy()

    def reset(self) -> None:
        self.reset_calls += 1

    def close(self) -> None:
        self.close_calls += 1
