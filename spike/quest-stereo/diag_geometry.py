"""THROWAWAY SPIKE diagnostic. Measures the ZED pair's actual rectification geometry.

Answers three questions with numbers instead of opinion:
  1. Are left/right vertically aligned? (vertical disparity breaks stereo fusion outright)
  2. What is the horizontal disparity, and is its sign consistent with left=left?
  3. What horizontal FOV does the image cover, and what is the baseline?
"""

from __future__ import annotations

import threading

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage

QOS = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST, reliability=QoSReliabilityPolicy.RELIABLE)


class Collector(Node):
    def __init__(self) -> None:
        super().__init__("quest_stereo_diag")
        self.images: dict[str, np.ndarray] = {}
        self.infos: dict[str, CameraInfo] = {}
        self.done = threading.Event()

        for eye in ("left", "right"):
            self.create_subscription(
                CompressedImage,
                f"/zed/zed_node/{eye}/image_rect_color/compressed",
                lambda msg, e=eye: self._image(e, msg),
                QOS,
            )
            self.create_subscription(
                CameraInfo,
                f"/zed/zed_node/{eye}/color/rect/camera_info",
                lambda msg, e=eye: self._info(e, msg),
                QOS,
            )

    def _image(self, eye: str, msg: CompressedImage) -> None:
        if eye not in self.images:
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            img = cv2.imdecode(buf, cv2.IMREAD_GRAYSCALE)
            if img is not None:
                self.images[eye] = img
        self._check()

    def _info(self, eye: str, msg: CameraInfo) -> None:
        self.infos.setdefault(eye, msg)
        self._check()

    def _check(self) -> None:
        if len(self.images) == 2 and len(self.infos) == 2:
            self.done.set()


def main() -> None:
    rclpy.init()
    node = Collector()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    if not node.done.wait(timeout=30):
        print(f"timed out: images={list(node.images)} infos={list(node.infos)}")
        return

    left, right = node.images["left"], node.images["right"]
    print(f"image size: {left.shape[1]}x{left.shape[0]}")

    for eye in ("left", "right"):
        info = node.infos[eye]
        k = np.array(info.k).reshape(3, 3)
        p = np.array(info.p).reshape(3, 4)
        fov_x = 2 * np.degrees(np.arctan(info.width / (2 * k[0, 0])))
        fov_y = 2 * np.degrees(np.arctan(info.height / (2 * k[1, 1])))
        print(
            f"{eye:5s} fx={k[0, 0]:8.2f} fy={k[1, 1]:8.2f} cx={k[0, 2]:7.2f} cy={k[1, 2]:7.2f} "
            f"hfov={fov_x:5.1f} vfov={fov_y:5.1f} P[0,3]={p[0, 3]:9.2f} P[1,3]={p[1, 3]:7.2f} D={np.array(info.d).round(4).tolist()}"
        )

    fx = np.array(node.infos["right"].k).reshape(3, 3)[0, 0]
    tx = np.array(node.infos["right"].p).reshape(3, 4)[0, 3]
    if fx:
        print(f"stereo baseline from P: {abs(tx / fx) * 1000:.1f} mm   (human IPD is ~63 mm)")

    # Global shift between the pair. dx > 0 means content sits further right in the left
    # image, which is the correct sign for a left/right pair that is not swapped.
    win = cv2.createHanningWindow((left.shape[1], left.shape[0]), cv2.CV_32F)
    (dx, dy), response = cv2.phaseCorrelate(np.float32(left), np.float32(right), win)
    print(f"global shift left->right: dx={dx:+.2f}px dy={dy:+.2f}px (confidence {response:.3f})")
    print(f"  vertical misalignment: {abs(dy):.2f} px  ({abs(dy) / left.shape[0] * 100:.2f}% of height)")

    # Disparity across the scene tells us the depth range the eyes are being asked to fuse.
    matcher = cv2.StereoSGBM.create(minDisparity=0, numDisparities=160, blockSize=7, P1=8 * 49, P2=32 * 49)
    disp = matcher.compute(left, right).astype(np.float32) / 16.0
    valid = disp[disp > 0]
    if valid.size:
        pct = np.percentile(valid, [5, 50, 95])
        print(f"disparity px  p5={pct[0]:.1f} p50={pct[1]:.1f} p95={pct[2]:.1f}  max={valid.max():.1f}")
        for label, d in (("p50", pct[1]), ("p95", pct[2])):
            if d > 0:
                print(f"  depth at {label}: {abs(tx) / d:.2f} m")
        # Angular disparity is what the eyes must actually converge; beyond ~1 deg is hard.
        fx_l = np.array(node.infos["left"].k).reshape(3, 3)[0, 0]
        print(f"  angular disparity p95: {np.degrees(np.arctan(pct[2] / fx_l)):.2f} deg")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
