"""Adapter A: ``TransportClient`` over a websocket using the shared msgpack-numpy
codec (design doc s5.4).

Connects lazily, reconnects on a dropped connection, and raises a clear error on
timeout. Uses the ``websockets`` synchronous client (``websockets.sync.client``)
so the node's inference worker can call ``predict`` as a plain blocking call.
``websockets`` is imported lazily so this module (and the package) import fine on
machines that only need :class:`FakeTransport`.
"""

from __future__ import annotations

import numpy as np

from .base import (
    Observation,
    TransportClient,
    packb,
    unpack_response_with_latency,
    unpackb,
)

DEFAULT_TIMEOUT_S = 5.0


class TransportTimeout(TimeoutError):
    """Raised when a websocket round-trip exceeds the configured timeout."""


class WebsocketMsgpackClient(TransportClient):
    """Websocket + msgpack-numpy transport (s5.4).

    Args:
        endpoint: e.g. ``ws://<your-gpu-host>:8765`` (``GPU_INFER_ENDPOINT``).
        timeout_s: per-call round-trip timeout in seconds.
    """

    def __init__(self, endpoint: str, timeout_s: float = DEFAULT_TIMEOUT_S) -> None:
        self.endpoint = endpoint
        self.timeout_s = float(timeout_s)
        self._conn = None  # active websocket connection, or None
        # Server-reported predict_ms (model compute time) from the most recent
        # predict() call, or None before the first call / if the server didn't
        # send one. NOT part of the TransportClient ABC -- an optional latency
        # hook the node reads via getattr(transport, "last_predict_ms", None)
        # for its throttled inference-latency log (design note, Change 2a).
        self.last_predict_ms: float | None = None

    # -- connection management ------------------------------------------------

    def _connect(self):
        # Lazy import keeps the package usable without the websockets dep.
        from websockets.sync.client import connect

        return connect(
            self.endpoint,
            compression=None,
            max_size=None,
            open_timeout=self.timeout_s,
        )

    def _ensure_conn(self):
        if self._conn is None:
            self._conn = self._connect()
        return self._conn

    def _drop_conn(self) -> None:
        if self._conn is not None:
            try:
                self._conn.close()
            except Exception:  # noqa: BLE001 -- best-effort teardown
                pass
            self._conn = None

    def _roundtrip(self, frame: bytes) -> bytes:
        """Send one frame, return one reply; reconnect once on a broken pipe."""
        # Import here so the error types are available without a hard top-level dep.
        from websockets.exceptions import ConnectionClosed

        for attempt in (0, 1):
            try:
                conn = self._ensure_conn()
                conn.send(frame)
                return conn.recv(timeout=self.timeout_s)
            except TimeoutError as exc:
                self._drop_conn()
                raise TransportTimeout(
                    f"no reply from {self.endpoint} within {self.timeout_s}s"
                ) from exc
            except (ConnectionClosed, OSError) as exc:
                # Stale connection -- drop and retry once with a fresh connect.
                self._drop_conn()
                if attempt == 1:
                    raise ConnectionError(
                        f"websocket to {self.endpoint} failed: {exc}"
                    ) from exc
        raise AssertionError("unreachable")

    # -- TransportClient ------------------------------------------------------

    def predict(self, obs: Observation) -> np.ndarray:
        from .base import pack_request

        reply = self._roundtrip(pack_request(obs))
        actions, predict_ms = unpack_response_with_latency(reply)
        self.last_predict_ms = predict_ms
        return actions

    def reset(self) -> None:
        reply = self._roundtrip(packb({"kind": "reset"}))
        obj = unpackb(reply)
        if not (isinstance(obj, dict) and obj.get("ok")):
            raise RuntimeError(f"reset failed: {obj!r}")

    def close(self) -> None:
        self._drop_conn()
