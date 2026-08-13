"""THROWAWAY SPIKE experiment. Tests whether trimming an unused ZED stream reaches 30 Hz.

The wrapper's video stage measures 34-37 ms against a 33.3 ms budget, so it publishes every
other grab and lands on exactly half rate. It is only just over, and it is also publishing an
`rgb` stream that duplicates the left eye and has no subscribers. This removes that stream,
measures, and restores the original value.
"""

from __future__ import annotations

import argparse
import re
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CompressedImage

TOPICS = {
    "left": "/zed/zed_node/left/image_rect_color/compressed",
    "right": "/zed/zed_node/right/image_rect_color/compressed",
}
FREQ = re.compile(r"Mean Frequency:\s*([\d.]+)\s*Hz\s*\(([\d.]+)%\)")
PROC = re.compile(r"Processing Time:\s*([\d.]+)")


class Harness(Node):
    def __init__(self) -> None:
        super().__init__("quest_stereo_stream_tuner")
        qos = QoSProfile(depth=10, history=QoSHistoryPolicy.KEEP_LAST, reliability=QoSReliabilityPolicy.RELIABLE)
        self.counts = dict.fromkeys(TOPICS, 0)
        for eye, topic in TOPICS.items():
            self.create_subscription(CompressedImage, topic, lambda m, e=eye: self._hit(e), qos)
        self.video = None
        self.proc_ms = None
        self.create_subscription(DiagnosticArray, "/diagnostics", self._diag, 10)
        self.getter = self.create_client(GetParameters, "/zed/zed_node/get_parameters")
        self.setter = self.create_client(SetParameters, "/zed/zed_node/set_parameters")

    def _hit(self, eye: str) -> None:
        self.counts[eye] += 1

    def _diag(self, msg: DiagnosticArray) -> None:
        for status in msg.status:
            for kv in status.values:
                if kv.key != "Video/Depth":
                    continue
                if (m := FREQ.search(kv.value)) is not None:
                    self.video = (float(m.group(1)), float(m.group(2)))
                elif (m := PROC.search(kv.value)) is not None:
                    self.proc_ms = float(m.group(1)) * 1000

    def read_bool(self, name: str) -> bool:
        future = self.getter.call_async(GetParameters.Request(names=[name]))
        rclpy.spin_until_future_complete(self, future, timeout_sec=10)
        if future.result() is None:
            raise SystemExit(f"could not read {name}")
        return future.result().values[0].bool_value

    def write_bool(self, name: str, value: bool) -> bool:
        param = Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value))
        future = self.setter.call_async(SetParameters.Request(parameters=[param]))
        rclpy.spin_until_future_complete(self, future, timeout_sec=10)
        result = future.result()
        if result is None:
            return False
        for r in result.results:
            if not r.successful:
                print(f"    set refused: {r.reason}")
                return False
        return True

    def measure(self, seconds: float) -> str:
        for eye in self.counts:
            self.counts[eye] = 0
        self.video = None
        start = time.monotonic()
        while time.monotonic() - start < seconds:
            rclpy.spin_once(self, timeout_sec=0.05)
        elapsed = time.monotonic() - start
        wrapper = f"{self.video[0]:.1f} Hz ({self.video[1]:.1f}%)" if self.video else "n/a"
        return (
            f"delivered left={self.counts['left'] / elapsed:5.1f} Hz "
            f"right={self.counts['right'] / elapsed:5.1f} Hz | "
            f"wrapper video stage {wrapper} | encode {self.proc_ms or 0:.1f} ms"
        )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--param", default="video.publish_rgb")
    parser.add_argument("--seconds", type=float, default=15.0)
    args = parser.parse_args()

    rclpy.init()
    node = Harness()
    for client, name in ((node.getter, "get_parameters"), (node.setter, "set_parameters")):
        if not client.wait_for_service(timeout_sec=15):
            raise SystemExit(f"ZED {name} unavailable")

    original = node.read_bool(args.param)
    print(f"{args.param} is currently {original}")
    print(f"  before: {node.measure(args.seconds)}")

    try:
        if not node.write_bool(args.param, not original):
            print(f"  could not change {args.param} at runtime (likely needs a node restart)")
        else:
            time.sleep(4)
            print(f"  after {args.param}={not original}: {node.measure(args.seconds)}")
    finally:
        restored = node.write_bool(args.param, original)
        print(f"  restored {args.param}={original}: {'ok' if restored else 'FAILED - please check'}")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
