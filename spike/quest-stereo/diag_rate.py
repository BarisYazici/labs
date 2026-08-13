"""THROWAWAY SPIKE diagnostic. Measures the rate actually delivered to callbacks.

The publisher sends both eyes at 30 Hz, but the bridge only sees ~16 Hz, so frames are being
lost in the receive path. This isolates the cause by varying one thing at a time: queue depth,
executor type, and how many topics one process subscribes to.
"""

from __future__ import annotations

import argparse
import time

import re

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CompressedImage

FREQ = re.compile(r"Mean Frequency:\s*([\d.]+)\s*Hz\s*\(([\d.]+)%\)")
PROC = re.compile(r"Processing Time:\s*([\d.]+)")

TOPICS = {
    "left": "/zed/zed_node/left/image_rect_color/compressed",
    "right": "/zed/zed_node/right/image_rect_color/compressed",
}


class Counter(Node):
    def __init__(self, eyes: list[str], depth: int) -> None:
        super().__init__("quest_stereo_rate")
        self.counts = dict.fromkeys(eyes, 0)
        self.bytes = dict.fromkeys(eyes, 0)
        qos = QoSProfile(
            depth=depth,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        for eye in eyes:
            self.create_subscription(CompressedImage, TOPICS[eye], lambda m, e=eye: self._hit(e, m), qos)

        # What the wrapper itself claims, so the publisher's view and ours can be compared.
        self.video: tuple[float, float] | None = None
        self.proc_ms: float | None = None
        self.create_subscription(DiagnosticArray, "/diagnostics", self._diag, 10)

    def _hit(self, eye: str, msg: CompressedImage) -> None:
        self.counts[eye] += 1
        self.bytes[eye] += len(msg.data)

    def _diag(self, msg: DiagnosticArray) -> None:
        for status in msg.status:
            for kv in status.values:
                if kv.key != "Video/Depth":
                    continue
                if (m := FREQ.search(kv.value)) is not None:
                    self.video = (float(m.group(1)), float(m.group(2)))
                elif (m := PROC.search(kv.value)) is not None:
                    self.proc_ms = float(m.group(1)) * 1000


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--eyes", default="left,right")
    parser.add_argument("--depth", type=int, default=1)
    parser.add_argument("--executor", choices=["single", "multi"], default="single")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--label", default="")
    args = parser.parse_args()

    eyes = [e for e in args.eyes.split(",") if e]
    rclpy.init()
    node = Counter(eyes, args.depth)
    executor = MultiThreadedExecutor(num_threads=4) if args.executor == "multi" else SingleThreadedExecutor()
    executor.add_node(node)

    # Let discovery settle before the measurement window opens.
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
    for eye in eyes:
        node.counts[eye] = 0
        node.bytes[eye] = 0

    start = time.monotonic()
    deadline = start + args.seconds
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
    elapsed = time.monotonic() - start

    label = args.label or f"eyes={args.eyes} depth={args.depth} executor={args.executor}"
    rates = "  ".join(f"{eye}={node.counts[eye] / elapsed:5.1f}Hz" for eye in eyes)
    total_mb = sum(node.bytes.values()) / elapsed / 1e6
    kb = max(node.bytes.values()) / max(1, max(node.counts.values())) / 1024 if node.counts else 0
    wrapper = f"wrapper {node.video[0]:5.1f}Hz ({node.video[1]:5.1f}%)" if node.video else "wrapper n/a"
    print(
        f"{label:44s} {rates}  {kb:5.0f}KB/frame  {total_mb:5.2f} MB/s  "
        f"{wrapper}  elab {node.proc_ms or 0:5.1f}ms"
    )

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
