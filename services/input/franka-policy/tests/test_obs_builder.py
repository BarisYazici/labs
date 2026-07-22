"""Tests for pure policy observation assembly and image encoding."""
import os
import sys

import numpy as np
import pytest

_REPO = os.path.normpath(
    os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "..", "..")
)
_ROBOTIQ = os.path.join(_REPO, "services", "libs", "robotiq_conventions", "src")
if _ROBOTIQ not in sys.path:
    sys.path.insert(0, _ROBOTIQ)
_PKG = os.path.normpath(
    os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "src", "franka_policy")
)
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)

from config import MODEL_CONTRACTS  # noqa: E402
from obs_builder import (  # noqa: E402
    CAMERA_ROLES,
    ObservationActionGate,
    adapt_observation,
    encode_jpegs,
    resize_and_encode,
    stale_roles,
)
from chunk_buffer import ChunkBuffer  # noqa: E402
from rot6d import rot6d_to_euler_xyz  # noqa: E402


def test_adapt_observation_selects_the_contract_pose_frame():
    fk = [0.4, 0.0, 0.3, 0.1, -0.2, 0.3]
    measured = [0.5, -0.1, 0.2, -0.2, 0.3, -0.4]
    droid = adapt_observation(MODEL_CONTRACTS["droid_ft5"], fk, measured, 0.4)
    station = adapt_observation(
        MODEL_CONTRACTS["fr3_station_rot6d10"], fk, measured, 0.4
    )

    np.testing.assert_array_equal(droid[:3], np.asarray(fk[:3], dtype=np.float32))
    np.testing.assert_array_equal(station[:3], np.asarray(measured[:3], dtype=np.float32))
    assert droid[9] == pytest.approx(0.5)
    assert station[9] == pytest.approx(0.4)
    np.testing.assert_allclose(rot6d_to_euler_xyz(droid[3:9]), fk[3:], atol=1e-6)
    np.testing.assert_allclose(rot6d_to_euler_xyz(station[3:9]), measured[3:], atol=1e-6)


@pytest.mark.parametrize(
    "fk,measured,gripper",
    [
        ([np.nan] * 6, np.zeros(6), 0.0),
        (np.zeros(6), [np.inf] * 6, 0.0),
        (np.zeros(6), np.zeros(6), np.nan),
    ],
)
def test_adapt_observation_rejects_nonfinite_values(fk, measured, gripper):
    with pytest.raises(ValueError, match="invalid"):
        adapt_observation(MODEL_CONTRACTS["droid_ft5"], fk, measured, gripper)


def test_invalid_observation_clears_buffer_and_blocks_stale_actions():
    buffer = ChunkBuffer(action_dim=10)
    gate = ObservationActionGate(buffer)
    epoch = gate.snapshot_epoch()
    assert gate.mark_valid(epoch)
    buffer.push(np.ones((2, 10), dtype=np.float32))

    gate.invalidate()

    action, action_epoch, valid = gate.pop_if_valid(enabled=True)
    assert action is None
    assert action_epoch is None
    assert valid is False
    assert buffer.fill_fraction() == 0.0


def test_actions_resume_only_after_new_valid_observation():
    buffer = ChunkBuffer(action_dim=10)
    gate = ObservationActionGate(buffer)
    stale_epoch = gate.snapshot_epoch()
    gate.invalidate()

    assert gate.mark_valid(stale_epoch) is False
    assert gate.push_if_current(stale_epoch, np.ones((1, 10), dtype=np.float32)) is False
    assert gate.pop_if_valid(enabled=True) == (None, None, False)

    fresh_epoch = gate.snapshot_epoch()
    assert gate.mark_valid(fresh_epoch)
    fresh = np.full((1, 10), 2.0, dtype=np.float32)
    assert gate.push_if_current(fresh_epoch, fresh)
    action, action_epoch, valid = gate.pop_if_valid(enabled=True)
    np.testing.assert_array_equal(action, fresh[0])
    assert action_epoch == fresh_epoch
    assert valid is True


def test_action_popped_before_invalidation_cannot_execute_afterward():
    buffer = ChunkBuffer(action_dim=10)
    gate = ObservationActionGate(buffer)
    epoch = gate.snapshot_epoch()
    assert gate.mark_valid(epoch)
    buffer.push(np.ones((1, 10), dtype=np.float32))
    action, action_epoch, valid = gate.pop_if_valid(enabled=True)
    assert action is not None and valid

    gate.invalidate()
    published = []
    assert gate.run_if_current(action_epoch, lambda: published.append(action)) is False
    assert published == []


def test_camera_roles_are_the_frozen_set():
    assert set(CAMERA_ROLES) == {"wrist", "exterior_1", "exterior_2"}


def test_encode_jpegs_rejects_wrong_role_keys():
    pytest.importorskip("cv2")
    img = np.zeros((8, 8, 3), np.uint8)
    with pytest.raises(ValueError):
        encode_jpegs({"wrist": img, "exterior_1": img})


def test_resize_1280x720_to_480x640_decodes_to_target_shape():
    cv2 = pytest.importorskip("cv2")
    rgb = np.random.randint(0, 255, (720, 1280, 3), np.uint8)
    jpeg = resize_and_encode(rgb, size=(480, 640), quality=90)
    assert isinstance(jpeg, (bytes, bytearray)) and len(jpeg) > 0
    dec = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    assert dec.shape == (480, 640, 3)


def test_encode_jpegs_returns_exact_role_keys():
    pytest.importorskip("cv2")
    imgs = {r: np.random.randint(0, 255, (720, 1280, 3), np.uint8) for r in CAMERA_ROLES}
    out = encode_jpegs(imgs)
    assert set(out) == set(CAMERA_ROLES)
    assert all(isinstance(out[r], (bytes, bytearray)) and out[r] for r in CAMERA_ROLES)


def test_stale_roles_reports_only_frames_older_than_the_limit():
    assert stale_roles({"wrist": 0.01, "exterior_1": 3.2, "exterior_2": 0.5}, 0.5) == [
        "exterior_1"
    ]
    assert stale_roles({"wrist": 999.0}, 0.0) == []


def test_jpeg_color_order_round_trips_without_channel_swap():
    cv2 = pytest.importorskip("cv2")
    rgb = np.empty((480, 640, 3), np.uint8)
    rgb[..., 0], rgb[..., 1], rgb[..., 2] = 200, 100, 50
    dec = cv2.imdecode(
        np.frombuffer(resize_and_encode(rgb, quality=100), np.uint8), cv2.IMREAD_COLOR
    )
    assert abs(int(dec[..., 0].mean()) - 200) < 6
    assert abs(int(dec[..., 1].mean()) - 100) < 6
    assert abs(int(dec[..., 2].mean()) - 50) < 6
