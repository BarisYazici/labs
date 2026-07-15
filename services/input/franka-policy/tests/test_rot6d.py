"""Tests for franka_policy.rot6d — the train/serve rotation mirror (§ design).

PURE numpy (no cv2/mujoco) so nothing skips. Verifies the round-trip
euler->rot6d->euler to ~1e-6 over random rotations, rot6d->matrix orthonormality
(R^T R = I, det = +1), and that the math matches the droid source-of-truth
convention (extrinsic xyz, == scipy "xyz") whenever scipy is importable.
"""
import os
import sys

import numpy as np
import pytest

_PKG = os.path.normpath(
    os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "src", "franka_policy")
)
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)

from rot6d import (  # noqa: E402
    euler_xyz_to_rot6d, rot6d_to_euler_xyz, rot6d_to_matrix, _euler_xyz_to_matrix,
)


def _rand_euler(rng, n):
    """Random extrinsic-xyz euler, pitch kept off the ±pi/2 gimbal seam so the
    euler representation is unique and the round-trip is exact."""
    roll = rng.uniform(-np.pi, np.pi, n)
    pitch = rng.uniform(-np.pi / 2 + 0.05, np.pi / 2 - 0.05, n)
    yaw = rng.uniform(-np.pi, np.pi, n)
    return np.stack([roll, pitch, yaw], axis=-1)


def test_rot6d_shapes():
    r6 = euler_xyz_to_rot6d([0.1, -0.2, 0.3])
    assert r6.shape == (6,)
    e = rot6d_to_euler_xyz(r6)
    assert e.shape == (3,)


def test_euler_rot6d_roundtrip_1e6():
    rng = np.random.default_rng(0)
    eul = _rand_euler(rng, 4000)
    back = rot6d_to_euler_xyz(euler_xyz_to_rot6d(eul))
    # Compare wrap-safe (both already in (-pi, pi]; defensively wrap the diff).
    diff = (back - eul + np.pi) % (2 * np.pi) - np.pi
    assert np.max(np.abs(diff)) < 1e-6


def test_rot6d_to_matrix_orthonormal_det_plus_one():
    rng = np.random.default_rng(1)
    # Feed ARBITRARY (non-orthonormal) 6-vectors: Gram-Schmidt must still yield a
    # proper rotation (orthonormal, det +1).
    for _ in range(500):
        r6 = rng.standard_normal(6)
        R = rot6d_to_matrix(r6)
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-9)
        assert np.isclose(np.linalg.det(R), 1.0, atol=1e-9)


def test_euler_to_rot6d_is_first_two_columns():
    # The 6-vector is exactly columns 0 and 1 of the rotation matrix (droid layout).
    e = [0.3, -0.4, 1.1]
    R = _euler_xyz_to_matrix(e)
    r6 = euler_xyz_to_rot6d(e)
    np.testing.assert_allclose(r6[:3], R[:, 0], atol=1e-12)
    np.testing.assert_allclose(r6[3:6], R[:, 1], atol=1e-12)


def test_matches_scipy_extrinsic_xyz():
    Rt = pytest.importorskip("scipy.spatial.transform").Rotation
    rng = np.random.default_rng(2)
    for e in _rand_euler(rng, 200):
        np.testing.assert_allclose(
            _euler_xyz_to_matrix(e), Rt.from_euler("xyz", e).as_matrix(), atol=1e-9)
