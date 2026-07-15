"""6D rotation representation (Zhou et al., CVPR 2019) — train/serve mirror.

The ``act_wrench_dagger_ft4`` checkpoint was trained on the
``cartesian_position_rot6d`` dataset: orientation is the first two COLUMNS of the
rotation matrix (a continuous, wrap-free 6-vector) instead of the ±pi-wrapping
XYZ-euler. To feed that policy and to decode its action we must reproduce the
EXACT math used at training/conversion time.

SOURCE OF TRUTH (mirrored 1:1 — do not "improve" the formulas; matches the
original DROID lerobot collection rotation math):
    euler_xyz_to_matrix  -> _euler_xyz_to_matrix  (extrinsic-xyz: R = Rz·Ry·Rx)
    matrix_to_euler_xyz  -> _matrix_to_euler_xyz
    euler_to_rot6d       -> euler_xyz_to_rot6d    (concat of columns 0 and 1)
    rot6d_to_euler       -> rot6d_to_euler_xyz    (Gram-Schmidt, then matrix->euler)

This is byte-for-byte the same convention as franka_ik.teleop_core.pose_to_xyz_euler,
which builds the state euler via scipy ``Rotation.as_euler("xyz")`` (extrinsic xyz);
the droid matrix<->euler helpers above match scipy's "xyz" to ~1e-16, so state that
goes out as rot6d and action that comes back as euler stay in one consistent frame.

Numpy-only (no scipy/mujoco) so it unit-tests without any heavy dep, mirroring the
obs_builder / config split. The euler output is passed through franka_ik's
``normalize_euler`` for a single, shared wrap convention with the rest of the stack.
"""
import numpy as np

# Single source of truth for the (-pi, pi] wrap (do not fork the math); a path
# fallback makes the import work in tests / ad-hoc runs where franka_ik isn't yet
# installed on PYTHONPATH (identical glue to action_convert.py).
try:
    from franka_ik import normalize_euler
except ImportError:  # pragma: no cover - path glue for tests / dev runs
    import os
    import sys

    _FRANKA_IK_SRC = os.path.normpath(os.path.join(
        os.path.dirname(os.path.realpath(__file__)),
        "..", "..", "..", "..", "libs", "franka_ik", "src"))
    if _FRANKA_IK_SRC not in sys.path:
        sys.path.insert(0, _FRANKA_IK_SRC)
    from franka_ik import normalize_euler


def _euler_xyz_to_matrix(euler):
    """(...,3) extrinsic-xyz Euler -> (...,3,3) rotation matrix.

    Mirrors droid config.euler_xyz_to_matrix: R = Rz(yaw)·Ry(pitch)·Rx(roll),
    i.e. scipy's ``from_euler("xyz")`` (extrinsic). euler = [roll, pitch, yaw].
    """
    euler = np.asarray(euler, dtype="float64")
    a, b, g = euler[..., 0], euler[..., 1], euler[..., 2]  # roll, pitch, yaw
    ca, sa, cb, sb, cg, sg = np.cos(a), np.sin(a), np.cos(b), np.sin(b), np.cos(g), np.sin(g)
    R = np.empty(euler.shape[:-1] + (3, 3), dtype="float64")
    R[..., 0, 0] = cg * cb
    R[..., 0, 1] = cg * sb * sa - sg * ca
    R[..., 0, 2] = cg * sb * ca + sg * sa
    R[..., 1, 0] = sg * cb
    R[..., 1, 1] = sg * sb * sa + cg * ca
    R[..., 1, 2] = sg * sb * ca - cg * sa
    R[..., 2, 0] = -sb
    R[..., 2, 1] = cb * sa
    R[..., 2, 2] = cb * ca
    return R


def _matrix_to_euler_xyz(R):
    """(...,3,3) rotation matrix -> (...,3) extrinsic-xyz Euler [roll, pitch, yaw].

    Mirrors droid config.matrix_to_euler_xyz exactly (no normalize_euler there;
    arctan2/arcsin already return the principal branch). Callers here wrap once.
    """
    R = np.asarray(R, dtype="float64")
    pitch = np.arcsin(np.clip(-R[..., 2, 0], -1.0, 1.0))
    roll = np.arctan2(R[..., 2, 1], R[..., 2, 2])
    yaw = np.arctan2(R[..., 1, 0], R[..., 0, 0])
    return np.stack([roll, pitch, yaw], axis=-1)


def euler_xyz_to_rot6d(euler):
    """(...,3) extrinsic-xyz Euler -> (...,6) rot6d (Zhou et al.).

    Mirrors droid config.euler_to_rot6d: the 6-vector is the first two COLUMNS of
    the rotation matrix, column-major -> concat([R[:,0], R[:,1]]). Used to build
    the 10-dim policy state10 = [xyz, rot6d(6), gripper].
    """
    R = _euler_xyz_to_matrix(euler)
    return np.concatenate([R[..., :, 0], R[..., :, 1]], axis=-1)


def rot6d_to_euler_xyz(r6):
    """(...,6) rot6d -> (...,3) extrinsic-xyz Euler [roll, pitch, yaw], wrap-normalized.

    Mirrors droid config.rot6d_to_euler: recover an orthonormal R from the 6-vector
    by Gram-Schmidt (Zhou et al.) — b1=norm(a1); b2=norm(a2-(b1·a2)b1); b3=b1×b2;
    columns [b1 b2 b3] — then matrix->euler. The euler is then passed through
    normalize_euler for the shared (-pi, pi] convention (a no-op on the principal
    arctan2/arcsin branch, kept for one consistent wrap across the stack).
    """
    r6 = np.asarray(r6, dtype="float64")
    a1, a2 = r6[..., :3], r6[..., 3:6]
    b1 = a1 / np.linalg.norm(a1, axis=-1, keepdims=True)
    a2p = a2 - np.sum(b1 * a2, axis=-1, keepdims=True) * b1
    b2 = a2p / np.linalg.norm(a2p, axis=-1, keepdims=True)
    b3 = np.cross(b1, b2)
    R = np.stack([b1, b2, b3], axis=-1)  # columns
    return normalize_euler(_matrix_to_euler_xyz(R))


def rot6d_to_matrix(r6):
    """(...,6) rot6d -> (...,3,3) orthonormal rotation matrix (Gram-Schmidt).

    Exposed for tests (orthonormality / det=+1) and any caller that wants the
    matrix directly; the euler decoder above is the same recovery + matrix->euler.
    """
    r6 = np.asarray(r6, dtype="float64")
    a1, a2 = r6[..., :3], r6[..., 3:6]
    b1 = a1 / np.linalg.norm(a1, axis=-1, keepdims=True)
    a2p = a2 - np.sum(b1 * a2, axis=-1, keepdims=True) * b1
    b2 = a2p / np.linalg.norm(a2p, axis=-1, keepdims=True)
    b3 = np.cross(b1, b2)
    return np.stack([b1, b2, b3], axis=-1)
