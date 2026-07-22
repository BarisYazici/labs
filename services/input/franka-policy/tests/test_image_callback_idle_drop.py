"""Idle-CPU regression coverage for the ZED image callback.

Root cause (profiled 2026-07-21): while the policy is DISENGAGED the inference
worker never consumes ``self._images``, yet every ZED frame callback still did a
full-frame BGRA->RGB reorder + ``np.ascontiguousarray`` copy (~2.76 MB each) on
3 streams at ~29 Hz -- the node's single largest cost when nothing is running
(~58% of profiler samples). The fix drops the frame at the callback boundary
when ``_enabled`` is False, BEFORE any decode/copy/lock.

These tests pin the two halves of the contract:
  1. disengaged -> the frame is dropped cheaply (no decode, ``_images`` untouched);
  2. engaged    -> the frame is decoded + stored EXACTLY as before (live path
     unchanged, correct RGB channel order).

The module imports rclpy at import time, so (like test_no_motion_integration)
this runs in the baked franka-policy ROS image and skips in the host-only suite.
The node itself is built with ``__new__`` + a handful of attributes so no ROS
context / spin is required -- we exercise the pure callback closure directly.
"""

import threading
import types

import numpy as np
import pytest

rclpy = pytest.importorskip(
    "rclpy", reason="image-callback idle-drop test runs in the baked ROS image"
)

from franka_policy.policy_inference_node import PolicyInferenceNode  # noqa: E402


def _stub_node():
    """A PolicyInferenceNode shell with only the attributes _make_image_cb's
    closure touches -- no Node.__init__, no ROS context."""
    node = PolicyInferenceNode.__new__(PolicyInferenceNode)
    node._enabled = False
    node._lock = threading.Lock()
    node._images = {}
    node._image_ts = {}
    return node


def _bgra8_msg(height=8, width=8):
    """A minimal sensor_msgs/Image-like object for the callback (only the
    fields _cb reads: data, height, width, encoding)."""
    # Distinct per-channel values so an RGB reorder is observable: B=10 G=20 R=30 A=40.
    frame = np.zeros((height, width, 4), dtype=np.uint8)
    frame[..., 0] = 10  # B
    frame[..., 1] = 20  # G
    frame[..., 2] = 30  # R
    frame[..., 3] = 40  # A
    return types.SimpleNamespace(
        data=frame.tobytes(), height=height, width=width, encoding="bgra8"
    )


def test_frame_dropped_while_disengaged():
    node = _stub_node()
    node._enabled = False
    cb = node._make_image_cb("wrist")

    cb(_bgra8_msg())

    # Nothing decoded or stored: the expensive path never ran.
    assert node._images == {}
    assert node._image_ts == {}


def test_frame_stored_and_reordered_while_engaged():
    node = _stub_node()
    node._enabled = True
    cb = node._make_image_cb("wrist")

    cb(_bgra8_msg())

    assert "wrist" in node._images
    img = node._images["wrist"]
    # Live path unchanged: contiguous (H,W,3) RGB, alpha dropped, R/B swapped.
    assert img.shape == (8, 8, 3)
    assert img.flags["C_CONTIGUOUS"]
    assert tuple(img[0, 0]) == (30, 20, 10)  # R,G,B (was B=10,G=20,R=30)
    assert "wrist" in node._image_ts


def test_engage_after_idle_repopulates():
    """Drops while idle, then stores the first frame once engaged -- the engage
    transition recovers within one frame, no permanent starvation."""
    node = _stub_node()
    cb = node._make_image_cb("exterior_1")

    node._enabled = False
    cb(_bgra8_msg())
    assert node._images == {}

    node._enabled = True
    cb(_bgra8_msg())
    assert "exterior_1" in node._images
