"""THROWAWAY SPIKE. Bridges the ZED stereo pair to a WebXR page for a Quest 3.

Subscribes to the two ZED `.../compressed` topics and forwards the JPEG payloads to the
browser untouched -- no decode, no re-encode -- so the probe measures the transport and the
headset, not our CPU.
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import threading
import time
from pathlib import Path

import rclpy
import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage

HERE = Path(__file__).parent
EYES = ("left", "right")


class Eye:
    """Latest frame for one eye, plus enough history to report a receive rate."""

    def __init__(self) -> None:
        self.payload: bytes | None = None
        self.seq = 0
        self.fmt = ""
        self.stamps: list[float] = []
        self.lock = threading.Lock()

    def put(self, payload: bytes, fmt: str) -> None:
        now = time.monotonic()
        with self.lock:
            self.payload = payload
            self.seq += 1
            self.fmt = fmt
            self.stamps.append(now)
            if len(self.stamps) > 60:
                del self.stamps[:-60]

    def snapshot(self) -> tuple[bytes | None, int]:
        with self.lock:
            return self.payload, self.seq

    def stats(self) -> dict[str, object]:
        with self.lock:
            hz = 0.0
            if len(self.stamps) > 1:
                span = self.stamps[-1] - self.stamps[0]
                if span > 0:
                    hz = (len(self.stamps) - 1) / span
            return {
                "frames": self.seq,
                "hz": round(hz, 1),
                "kb": round(len(self.payload) / 1024, 1) if self.payload else 0,
                "format": self.fmt,
            }


class StereoBridge(Node):
    def __init__(self, topics: dict[str, str], info_topic: str) -> None:
        super().__init__("quest_stereo_spike")
        self.eyes = {name: Eye() for name in EYES}
        self.intrinsics: dict[str, float] | None = None
        # Depth 1 keeps only the newest frame: for a live view, a backlog is worse than a drop.
        qos = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        for name in EYES:
            topic = topics[name]
            self.create_subscription(
                CompressedImage,
                topic,
                lambda msg, eye=name: self.eyes[eye].put(bytes(msg.data), msg.format),
                qos,
            )
            self.get_logger().info(f"{name} eye <- {topic}")

        # The viewer needs the real intrinsics to map image pixels back to the angles the
        # camera saw them at. Guessing them is what makes a stereo view feel wrong.
        self.create_subscription(CameraInfo, info_topic, self._camera_info, qos)

    def _camera_info(self, msg: CameraInfo) -> None:
        # Track changes rather than caching the first message: changing grab_resolution also
        # changes the field of view, and stale intrinsics silently break the 1:1 angular
        # mapping the stereo view depends on.
        latest = {
            "fx": msg.k[0],
            "fy": msg.k[4],
            "cx": msg.k[2],
            "cy": msg.k[5],
            "width": float(msg.width),
            "height": float(msg.height),
        }
        if latest != self.intrinsics:
            self.intrinsics = latest
            self.get_logger().info(f"intrinsics changed: {latest}")


def build_app(bridge: StereoBridge) -> FastAPI:
    app = FastAPI()

    @app.get("/")
    async def index() -> FileResponse:
        return FileResponse(HERE / "index.html")

    @app.get("/stats")
    async def stats() -> JSONResponse:
        return JSONResponse({name: bridge.eyes[name].stats() for name in EYES})

    @app.get("/intrinsics")
    async def intrinsics() -> JSONResponse:
        if bridge.intrinsics is None:
            return JSONResponse({"error": "camera_info not received yet"}, status_code=503)
        return JSONResponse(bridge.intrinsics)

    @app.websocket("/ws/{eye}")
    async def stream(websocket: WebSocket, eye: str) -> None:
        if eye not in EYES:
            await websocket.close(code=4404)
            return
        await websocket.accept()
        target = bridge.eyes[eye]
        sent_seq = -1
        try:
            while True:
                payload, seq = target.snapshot()
                if payload is not None and seq != sent_seq:
                    await websocket.send_bytes(payload)
                    sent_seq = seq
                # Poll faster than the camera publishes so we never sit on a fresh frame.
                await asyncio.sleep(0.008)
        except WebSocketDisconnect:
            return

    return app


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=4100)
    parser.add_argument("--left", default="/zed/zed_node/left/image_rect_color/compressed")
    parser.add_argument("--right", default="/zed/zed_node/right/image_rect_color/compressed")
    parser.add_argument("--camera-info", default="/zed/zed_node/left/color/rect/camera_info")
    args = parser.parse_args()

    rclpy.init()
    bridge = StereoBridge({"left": args.left, "right": args.right}, args.camera_info)
    spinner = threading.Thread(target=rclpy.spin, args=(bridge,), daemon=True)
    spinner.start()

    config = uvicorn.Config(build_app(bridge), host="0.0.0.0", port=args.port, log_level="warning")  # noqa: S104
    print(f"quest-stereo spike on http://0.0.0.0:{args.port}", flush=True)
    try:
        uvicorn.Server(config).run()
    finally:
        with contextlib.suppress(Exception):
            bridge.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
