"""Tests for franka_policy.obs_builder — the wire-observation transforms (§9).

Covers: state7 assembly (PURE numpy, no skips), 1280x720->480x640 resize,
JPEG encode + color-order round-trip, and the exact-role-keys guard.  Heavy deps
(cv2) are guarded with importorskip so the suite still collects without them; the
state7 logic always runs.
"""
import os
import sys

import numpy as np
import pytest

# Make the package modules importable when running pytest from the package root
# (tests/ is a sibling of franka_policy/ under src/), matching franka-vr's tests.
_PKG = os.path.normpath(
    os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "src", "franka_policy")
)
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)

import obs_builder  # noqa: E402
from obs_builder import (  # noqa: E402
    build_state7, build_state10, build_state, resize_and_encode, encode_jpegs, CAMERA_ROLES,
    stale_roles,
)
from rot6d import rot6d_to_euler_xyz  # noqa: E402


# ---------------------------------------------------------------- state7 (pure)
def test_build_state7_concatenates_pose_and_gripper():
    cart = [0.4, 0.0, 0.3, np.pi, 0.0, -0.2]
    out = build_state7(cart, 0.7)
    assert out.shape == (7,)
    assert out.dtype == np.float32
    np.testing.assert_allclose(out[:6], cart, rtol=0, atol=1e-6)
    assert np.isclose(out[6], 0.7, atol=1e-6)


def test_build_state7_accepts_numpy_and_is_float32():
    out = build_state7(np.zeros(6), 0.0)
    assert out.dtype == np.float32
    assert out.shape == (7,)


# --------------------------------------------------------------- state10 (rot6d)
def test_build_state10_layout_and_dims():
    cart = [0.4, 0.0, 0.3, 0.1, -0.2, 0.3]
    out = build_state10(cart, 0.7)
    assert out.shape == (10,)
    assert out.dtype == np.float32
    np.testing.assert_allclose(out[:3], cart[:3], atol=1e-6)   # xyz passthrough
    assert np.isclose(out[9], 0.7, atol=1e-6)                  # gripper = last
    # The 6 middle entries decode back to the same euler the state carried.
    np.testing.assert_allclose(rot6d_to_euler_xyz(out[3:9]), cart[3:6], atol=1e-6)


def test_build_state_dispatch_by_action_space():
    cart = [0.4, 0.0, 0.3, 0.1, -0.2, 0.3]
    assert build_state("euler", cart, 0.5).shape == (7,)
    assert build_state("rot6d", cart, 0.5).shape == (10,)
    np.testing.assert_allclose(build_state("euler", cart, 0.5), build_state7(cart, 0.5))
    np.testing.assert_allclose(build_state("rot6d", cart, 0.5), build_state10(cart, 0.5))


# ---------------------------------------------------------------- roles
def test_camera_roles_are_the_frozen_set():
    assert set(CAMERA_ROLES) == {"wrist", "exterior_1", "exterior_2"}


def test_encode_jpegs_rejects_wrong_role_keys():
    cv2 = pytest.importorskip("cv2")  # encode_jpegs calls resize_and_encode -> cv2
    img = np.zeros((8, 8, 3), np.uint8)
    with pytest.raises(ValueError):
        encode_jpegs({"wrist": img, "exterior_1": img})  # missing exterior_2


# ---------------------------------------------------------------- resize/encode
def test_resize_1280x720_to_480x640_decodes_to_target_shape():
    cv2 = pytest.importorskip("cv2")
    rgb = np.random.randint(0, 255, (720, 1280, 3), np.uint8)
    jpeg = resize_and_encode(rgb, size=(480, 640), quality=90)
    assert isinstance(jpeg, (bytes, bytearray)) and len(jpeg) > 0
    dec = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    assert dec.shape == (480, 640, 3)  # (H, W, C)


def test_encode_jpegs_returns_exact_role_keys():
    pytest.importorskip("cv2")
    imgs = {r: np.random.randint(0, 255, (720, 1280, 3), np.uint8) for r in CAMERA_ROLES}
    out = encode_jpegs(imgs)
    assert set(out) == set(CAMERA_ROLES)
    for r in CAMERA_ROLES:
        assert isinstance(out[r], (bytes, bytearray)) and len(out[r]) > 0


# -------------------------------------------------- image-staleness gate (pure)
def test_stale_roles_none_stale_when_all_fresh():
    ages = {"wrist": 0.01, "exterior_1": 0.2, "exterior_2": 0.49}
    assert stale_roles(ages, max_age=0.5) == []


def test_stale_roles_reports_the_one_stale_role():
    ages = {"wrist": 0.01, "exterior_1": 3.2, "exterior_2": 0.1}
    assert stale_roles(ages, max_age=0.5) == ["exterior_1"]


def test_stale_roles_reports_all_when_all_stale_sorted():
    ages = {"wrist": 1.0, "exterior_2": 5.0, "exterior_1": 2.0}
    # sorted() by role name, not insertion/age order
    assert stale_roles(ages, max_age=0.5) == ["exterior_1", "exterior_2", "wrist"]


def test_stale_roles_boundary_age_equal_to_max_is_not_stale():
    # age > max_age is stale; age == max_age is NOT (strict inequality).
    assert stale_roles({"wrist": 0.5}, max_age=0.5) == []


def test_stale_roles_disabled_gate_returns_empty_even_if_ancient():
    # max_age <= 0 disables the gate unconditionally.
    ages = {"wrist": 999.0, "exterior_1": 999.0, "exterior_2": 999.0}
    assert stale_roles(ages, max_age=0.0) == []
    assert stale_roles(ages, max_age=-1.0) == []


def test_jpeg_color_order_round_trips_without_channel_swap():
    """A solid (R,G,B)=(200,100,50) block must decode back to ~(200,100,50).

    This is the load-bearing color-order check: we encode the RGB array AS-IS
    (no cvtColor), and the server decodes with cv2.imdecode; channel 0 must stay
    red.  A solid block is near-lossless under JPEG, so a tight tolerance holds.
    If obs_builder erroneously did an RGB<->BGR swap, channel 0 would come back
    ~50, not ~200.
    """
    cv2 = pytest.importorskip("cv2")
    rgb = np.empty((480, 640, 3), np.uint8)
    rgb[..., 0] = 200  # R
    rgb[..., 1] = 100  # G
    rgb[..., 2] = 50   # B
    jpeg = resize_and_encode(rgb, size=(480, 640), quality=100)
    dec = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    assert abs(int(dec[..., 0].mean()) - 200) < 6
    assert abs(int(dec[..., 1].mean()) - 100) < 6
    assert abs(int(dec[..., 2].mean()) - 50) < 6
