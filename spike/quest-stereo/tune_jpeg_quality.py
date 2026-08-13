"""THROWAWAY SPIKE experiment. Tests whether JPEG encode cost is what caps the ZED at 15 Hz.

The wrapper's video stage takes 32.4 ms against a 33.3 ms budget at quality 95, so it misses
every deadline and publishes every other frame. This sweeps jpeg_quality and reports, for each
setting, the rate the wrapper itself claims and the rate actually delivered to a subscriber.

Every change is reversible; --restore puts the original value back.
"""

from __future__ import annotations

import argparse
import re
import threading
import time

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CompressedImage

QUALITY_PARAMS = [
    ".zed_node.left.color.rect.image.jpeg_quality",
    ".zed_node.right.color.rect.image.jpeg_quality",
]
TOPICS = {
    "left": "/zed/zed_node/left/image_rect_color/compressed",
    "right": "/zed/zed_node/right/image_rect_color/compressed",
}
VIDEO_RATE = re.compile(r"Mean Frequency:\s*([\d.]+)\s*Hz\s*\(([\d.]+)%\)")


class Harness(Node):
    def __init__(self) -> None:
        super().__init__("quest_stereo_tuner")
        qos = QoSProfile(depth=10, history=QoSHistoryPolicy.KEEP_LAST, reliability=QoSReliabilityPolicy.RELIABLE)
        self.counts = dict.fromkeys(TOPICS, 0)
        self.sizes: dict[str, int] = dict.fromkeys(TOPICS, 0)
        for eye, topic in TOPICS.items():
            self.create_subscription(CompressedImage, topic, lambda m, e=eye: self._hit(e, m), qos)

        self.video_rate: tuple[float, float] | None = None
        self.video_time: float | None = None
        # DiagnosticArray would need diagnostic_msgs; parse the status strings generically.
        from diagnostic_msgs.msg import DiagnosticArray

        self.create_subscription(DiagnosticArray, "/diagnostics", self._diag, 10)

        self.get_params = self.create_client(GetParameters, "/zed/zed_node/get_parameters")
        self.set_params = self.create_client(SetParameters, "/zed/zed_node/set_parameters")

    def _hit(self, eye: str, msg: CompressedImage) -> None:
        self.counts[eye] += 1
        self.sizes[eye] = len(msg.data)

    def _diag(self, msg) -> None:  # noqa: ANN001
        for status in msg.status:
            for kv in status.values:
                if kv.key in {"Video/Depth", "Data Capture"} and "Mean Frequency" in kv.value:
                    m = VIDEO_RATE.search(kv.value)
                    if m and kv.key == "Video/Depth":
                        self.video_rate = (float(m.group(1)), float(m.group(2)))
                if kv.key == "Video/Depth" and "Processing Time" in kv.value:
                    m2 = re.search(r"Processing Time:\s*([\d.]+)", kv.value)
                    if m2:
                        self.video_time = float(m2.group(1))

    def read_quality(self) -> list[int]:
        req = GetParameters.Request(names=QUALITY_PARAMS)
        future = self.get_params.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10)
        if future.result() is None:
            raise SystemExit("could not read jpeg_quality")
        return [v.integer_value for v in future.result().values]

    def write_quality(self, quality: int) -> bool:
        params = [
            Parameter(
                name=name,
                value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=quality),
            )
            for name in QUALITY_PARAMS
        ]
        future = self.set_params.call_async(SetParameters.Request(parameters=params))
        rclpy.spin_until_future_complete(self, future, timeout_sec=10)
        result = future.result()
        if result is None:
            return False
        return all(r.successful for r in result.results)

    def measure(self, seconds: float) -> dict[str, float]:
        for eye in self.counts:
            self.counts[eye] = 0
        self.video_rate = None
        start = time.monotonic()
        while time.monotonic() - start < seconds:
            rclpy.spin_once(self, timeout_sec=0.05)
        elapsed = time.monotonic() - start
        return {
            "left_hz": self.counts["left"] / elapsed,
            "right_hz": self.counts["right"] / elapsed,
            "kb": self.sizes["left"] / 1024,
            "wrapper_hz": self.video_rate[0] if self.video_rate else float("nan"),
            "wrapper_pct": self.video_rate[1] if self.video_rate else float("nan"),
            "proc_ms": (self.video_time or 0) * 1000,
        }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--qualities", default="95,80,70,60")
    parser.add_argument("--seconds", type=float, default=14.0)
    parser.add_argument("--restore", type=int, default=None, help="just set this value and exit")
    args = parser.parse_args()

    rclpy.init()
    node = Harness()
    threading.Event().wait(2)

    for client, name in ((node.get_params, "get_parameters"), (node.set_params, "set_parameters")):
        if not client.wait_for_service(timeout_sec=15):
            raise SystemExit(f"ZED {name} service unavailable")

    original = node.read_quality()
    print(f"original jpeg_quality: {original}")

    if args.restore is not None:
        print(f"restoring to {args.restore}: {'ok' if node.write_quality(args.restore) else 'FAILED'}")
        node.destroy_node()
        rclpy.shutdown()
        return

    print(f"\n{'quality':>8} {'delivered L/R':>18} {'frame KB':>9} {'wrapper says':>16} {'encode ms':>10}")
    try:
        for quality in [int(q) for q in args.qualities.split(",")]:
            if not node.write_quality(quality):
                print(f"{quality:>8}   set FAILED (parameter may not be dynamic)")
                continue
            threading.Event().wait(3)
            m = node.measure(args.seconds)
            print(
                f"{quality:>8} {m['left_hz']:7.1f} /{m['right_hz']:6.1f} Hz {m['kb']:8.0f} "
                f"{m['wrapper_hz']:8.1f} Hz {m['wrapper_pct']:5.1f}% {m['proc_ms']:9.1f}"
            )
    finally:
        print(f"\nrestoring original {original[0]}: {'ok' if node.write_quality(original[0]) else 'FAILED'}")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
