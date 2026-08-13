"""WebSocket intake for WebXR poses.

Kept apart from WebXRPoseSource so the message contract is testable without a
socket, and so the source stays importable by tests that have no websockets.
"""

from __future__ import annotations

import asyncio
import json
import threading
from typing import Any, Callable

DEFAULT_POSE_PORT = 4102


async def consume_connection(source, connection, on_replace: Callable[[], Any] | None = None) -> None:
    """Feed one connection's messages into the source until it ends.

    Malformed messages are dropped rather than closing the connection: a single
    bad frame from the browser should not cost us the pose stream.
    """
    if on_replace is not None:
        on_replace()
    try:
        async for raw in connection:
            try:
                payload = json.loads(raw)
            except (TypeError, ValueError):
                continue
            source.submit(payload)
    finally:
        source.mark_disconnected()


def start_pose_server(
    source,
    *,
    host: str = "0.0.0.0",  # noqa: S104 - container runs network_mode: host
    port: int = DEFAULT_POSE_PORT,
    logger: Any = None,
) -> threading.Thread:
    """Run a websocket server on its own thread, feeding `source`.

    Only one browser is honoured at a time: a second page would otherwise
    interleave poses from two headsets into one arm command stream.
    """
    import websockets  # imported here so unit tests need not install it

    state: dict[str, Any] = {"current": None}

    async def handler(connection):
        previous = state["current"]
        state["current"] = connection

        def on_replace():
            if previous is not None and previous is not connection:
                if logger is not None:
                    logger.warning("WebXR pose: a new browser connection replaced the previous one")
                asyncio.create_task(previous.close())  # noqa: RUF006

        await consume_connection(source, connection, on_replace=on_replace)
        if state["current"] is connection:
            state["current"] = None

    async def serve():
        async with websockets.serve(handler, host, port, ping_interval=None):
            if logger is not None:
                logger.info(f"WebXR pose server listening on ws://{host}:{port}")
            await asyncio.Future()

    thread = threading.Thread(target=lambda: asyncio.run(serve()), daemon=True, name="webxr-pose-server")
    thread.start()
    return thread
