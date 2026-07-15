"""TransportClient ABC, the ``Observation`` dataclass, and the shared
msgpack-numpy wire codec.

This module is the FROZEN contract (design doc s5.3 / s5.4). Both the labs-side
``WebsocketMsgpackClient`` and the GPU-side ``franka_policy_server`` import the
codec helpers from here so the wire format has exactly one definition.

Dependency-light on purpose: only ``msgpack`` + ``numpy``. No ROS, no
``websockets``, no torch -- the GPU server must be able to import this without
the labs stack.

Wire codec (mirrors openpi's ``msgpack_numpy.py``):
    ndarray -> {b"__ndarray__": True, b"data": <raw tobytes>,
                b"dtype": <numpy dtype.str>, b"shape": <tuple>}
    np.generic scalar -> {b"__npgeneric__": True, b"data": <python scalar>,
                          b"dtype": <numpy dtype.str>}
No pickle is used anywhere; arrays are reconstructed from the raw buffer with
``np.ndarray(buffer=..., dtype=..., shape=...)`` so the bytes are preserved
exactly (raw ``tobytes`` + ``dtype`` + ``shape``).
"""

from __future__ import annotations

import abc
import functools
from dataclasses import dataclass, field

import msgpack
import numpy as np

# ---------------------------------------------------------------------------
# Observation (s5.1 / s5.3)
# ---------------------------------------------------------------------------


@dataclass
class Observation:
    """Single observation built in labs and sent over the wire.

    Attributes:
        state7: float32 ``(7,)`` == ``[x, y, z, roll, pitch, yaw, gripper]``.
            xyz in meters (robot base frame), rpy in radians (XYZ-euler,
            normalized), gripper in ``[0, 1]``.
        jpegs: keys EXACTLY ``{"wrist", "exterior_1", "exterior_2"}``; each value
            is the JPEG bytes of a 480(H)x640(W) image.
        task: language instruction (may be the empty string).
    """

    state7: np.ndarray
    jpegs: dict[str, bytes] = field(default_factory=dict)
    task: str = ""


# ---------------------------------------------------------------------------
# msgpack-numpy codec (shared, single source of truth)
# ---------------------------------------------------------------------------


def pack_array(obj):
    """msgpack ``default`` hook: encode numpy arrays / scalars losslessly.

    Mirrors openpi: raw ``tobytes`` + ``dtype.str`` + ``shape``. Unsupported
    dtype kinds (void/object/complex) raise ``ValueError``.
    """
    if isinstance(obj, (np.ndarray, np.generic)) and obj.dtype.kind in (
        "V",
        "O",
        "c",
    ):
        raise ValueError(f"Unsupported dtype: {obj.dtype}")
    if isinstance(obj, np.ndarray):
        return {
            b"__ndarray__": True,
            b"data": obj.tobytes(),
            b"dtype": obj.dtype.str,
            b"shape": obj.shape,
        }
    if isinstance(obj, np.generic):
        return {
            b"__npgeneric__": True,
            b"data": obj.item(),
            b"dtype": obj.dtype.str,
        }
    return obj


def unpack_array(obj):
    """msgpack ``object_hook``: rebuild numpy arrays / scalars from the wire."""
    if b"__ndarray__" in obj:
        return np.ndarray(
            buffer=obj[b"data"],
            dtype=np.dtype(obj[b"dtype"]),
            shape=obj[b"shape"],
        )
    if b"__npgeneric__" in obj:
        return np.dtype(obj[b"dtype"]).type(obj[b"data"])
    return obj


# Pre-bound msgpack entrypoints carrying the numpy hooks.
Packer = functools.partial(msgpack.Packer, default=pack_array)
packb = functools.partial(msgpack.packb, default=pack_array)
Unpacker = functools.partial(msgpack.Unpacker, object_hook=unpack_array)
unpackb = functools.partial(msgpack.unpackb, object_hook=unpack_array, raw=False)


def pack_request(obs: Observation) -> bytes:
    """Encode an :class:`Observation` into a ``predict`` request frame (s5.4).

    Wire shape::

        {"kind": "predict",
         "state":  <ndarray (7,) f32>,
         "images": {"wrist": <bytes>, "exterior_1": <bytes>, "exterior_2": <bytes>},
         "task":   <str>}

    The state is coerced to contiguous float32 so the byte layout is stable
    across producers.
    """
    state = np.ascontiguousarray(obs.state7, dtype=np.float32)
    payload = {
        "kind": "predict",
        "state": state,
        "images": dict(obs.jpegs),
        "task": obs.task,
    }
    return packb(payload)


# Supported action widths: 7 (euler [xyz,rpy,grip]) and 10 (rot6d
# [xyz,rot6d,grip]). The transport is otherwise dim-agnostic — it relays the
# server's native vectors and the labs side (ChunkBuffer / action_convert)
# enforces the configured layout.
_ACTION_WIDTHS = (7, 10)


def unpack_response(data: bytes) -> np.ndarray:
    """Decode a ``predict`` response frame into a ``(N, K)`` float32 action chunk.

    Accepts the wire shape ``{"actions": <ndarray (N,K) f32>, "predict_ms": ...}``
    where ``K`` is 7 (euler) or 10 (rot6d). If the server sent a bare string (error
    convention, mirroring openpi), it is raised as a :class:`RuntimeError`. The
    returned array is normalized to contiguous ``float32`` with shape ``(N, K)``.

    ``predict_ms`` is decoded but discarded here to keep this function's return
    type/API frozen for existing callers (test_transport_contract.py asserts a bare
    ndarray). Callers that also want the server-reported latency should use
    :func:`unpack_response_with_latency` instead.
    """
    actions, _predict_ms = unpack_response_with_latency(data)
    return actions


def unpack_response_with_latency(data: bytes) -> tuple[np.ndarray, float | None]:
    """Decode a ``predict`` response frame into ``(actions, predict_ms)``.

    Same decoding/validation as :func:`unpack_response`, but also returns the
    server-reported ``predict_ms`` (model compute time, ``None`` if the server
    didn't send one -- e.g. an older server or :class:`FakeTransport`). Used by
    :class:`WebsocketMsgpackClient.predict` to stash the latency on
    ``self.last_predict_ms`` for the node's latency instrumentation, without
    changing the ``TransportClient.predict`` -> ``np.ndarray`` ABC contract.
    """
    obj = unpackb(data)
    if isinstance(obj, str):
        raise RuntimeError(f"server error: {obj}")
    if not isinstance(obj, dict) or "actions" not in obj:
        raise ValueError(f"malformed predict response: {obj!r}")
    actions = np.ascontiguousarray(obj["actions"], dtype=np.float32)
    if actions.ndim == 1:
        actions = actions.reshape(1, -1)
    if actions.ndim != 2 or actions.shape[1] not in _ACTION_WIDTHS:
        raise ValueError(f"expected actions (N,7|10), got shape {actions.shape}")
    predict_ms = obj.get("predict_ms")
    if predict_ms is not None:
        predict_ms = float(predict_ms)
    return actions, predict_ms


# ---------------------------------------------------------------------------
# TransportClient ABC (s5.3) -- the swap seam
# ---------------------------------------------------------------------------


class TransportClient(abc.ABC):
    """Swap-seam interface between the labs node and the inference backend.

    Implementations: :class:`WebsocketMsgpackClient` (ship), :class:`FakeTransport`
    (tests/CI), and later a Zenoh-queryable adapter -- a one-file swap.
    """

    @abc.abstractmethod
    def predict(self, obs: Observation) -> np.ndarray:
        """Run inference; return the action chunk as ``(N, 7)`` float32 (N >= 1)."""
        raise NotImplementedError

    @abc.abstractmethod
    def reset(self) -> None:
        """Call at episode start; clears any server-side temporal state."""
        raise NotImplementedError

    def close(self) -> None:  # optional cleanup -- default no-op
        """Release resources (connections, threads). Default no-op."""
        return None
