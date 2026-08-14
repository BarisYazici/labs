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


def resolve_pose_port(raw: Any) -> int:
    """Validate VR_POSE_PORT, naming it in every failure.

    Without this a typo raised a bare int() traceback at node startup, leaving the
    operator to guess which of the pose variables was wrong.
    """
    if raw is None or str(raw).strip() == "":
        return DEFAULT_POSE_PORT
    try:
        port = int(str(raw).strip())
    except (TypeError, ValueError):
        raise ValueError(f"VR_POSE_PORT must be an integer port, got {raw!r}") from None
    if not (1 <= port <= 65535):
        raise ValueError(f"VR_POSE_PORT must be between 1 and 65535, got {port}")
    return port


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

    def log(level: str, message: str) -> None:
        #  No logger must not mean silence: this thread's failures are otherwise
        #  invisible, which is how a bind error came to leave the node running with a
        #  source that could never receive a frame.
        #
        #  One call site per severity, and never propagate: rclpy caches severity per
        #  caller source location, so a shared `emit(message)` line raises on the second
        #  severity, and an exception here would take down the intake thread.
        if logger is None:
            print(f"[franka_vr] {message}")
            return
        try:
            if level == "warning":
                logger.warning(message)
            elif level == "error":
                logger.error(message)
            else:
                logger.info(message)
        except Exception:  # noqa: BLE001 - logging must never break the pose intake
            print(f"[franka_vr] {message}")

    state: dict[str, Any] = {"current": None}

    async def handler(connection):
        previous = state["current"]
        state["current"] = connection
        log("info", "WebXR pose: browser connected")

        def on_replace():
            if previous is not None and previous is not connection:
                log("warning", "WebXR pose: a new browser connection replaced the previous one")
                asyncio.create_task(previous.close())  # noqa: RUF006

        try:
            await consume_connection(source, connection, on_replace=on_replace)
        finally:
            log("info", "WebXR pose: browser disconnected")
            if state["current"] is connection:
                state["current"] = None

    async def serve():
        async with websockets.serve(handler, host, port, ping_interval=None):
            log("info", f"WebXR pose server listening on ws://{host}:{port}")
            await asyncio.Future()

    def run():
        try:
            asyncio.run(serve())
        except Exception as exc:  # noqa: BLE001 - a dead thread must not be silent
            #  Almost always the port already being bound (another franka-vr, or
            #  pose_echo.py left running). Nothing would reach the source after this,
            #  so it has to be visible where the operator is looking.
            log(
                "error",
                f"WebXR pose server on {host}:{port} stopped: {exc!r}. "
                "No browser pose can reach this node until it is restarted.",
            )

    thread = threading.Thread(target=run, daemon=True, name="webxr-pose-server")
    thread.start()
    return thread
