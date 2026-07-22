"""FK cross-check for ``services.fr3_kinematics.Fr3Kinematics``.

The FR3 visual meshes + URDF are fetched at build time by
``scripts/fetch_urdf_assets.sh`` (they are absent from git history), so these
tests locate the assets via ``FR3_ASSETS_DIR`` or the in-repo ``assets/`` dir,
running the fetch script once if they are missing. They are skipped ONLY when
the assets cannot be produced (no network to clone franka_description) -- never
gated on an opt-in env var.

Correctness is cross-checked against the in-repo kinematics-only MuJoCo model
(``franka_ik.mujoco_ik.MujocoIKSolver``), a test-only oracle: its ``wrist_site``
sits at the FR3 flange (``fr3_link8``/``fr3_hand`` origin), so URDF FK of that
frame must agree with the MuJoCo FK to sub-millimetre precision.
"""

import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

_SERVICE_ROOT = Path(__file__).resolve().parents[1]
_FETCH_SCRIPT = _SERVICE_ROOT / "scripts" / "fetch_urdf_assets.sh"

# DROID/FR3 home posture (7 arm joints).
HOME_Q = np.array([0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785])


def _assets_dir() -> Path:
    return Path(os.environ.get("FR3_ASSETS_DIR", _SERVICE_ROOT / "assets"))


@pytest.fixture(scope="module")
def urdf_path() -> Path:
    """Path to the fetched fr3.urdf; produced by the fetch script if absent."""
    assets = _assets_dir()
    urdf = assets / "fr3.urdf"
    if not urdf.exists():
        try:
            subprocess.run(
                ["bash", str(_FETCH_SCRIPT), str(assets)],
                check=True,
                capture_output=True,
                timeout=300,
            )
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired, OSError) as exc:
            pytest.skip(f"FR3 assets unavailable and fetch failed (no network?): {exc}")
    if not urdf.exists():
        pytest.skip("FR3 assets could not be produced")
    return urdf


@pytest.fixture(scope="module")
def kin(urdf_path):
    from services.fr3_kinematics import Fr3Kinematics

    return Fr3Kinematics(urdf_path)


# The FK oracle lives in the in-repo franka_ik uv project (not an episode-viz
# dependency). Add its src/ to sys.path for tests only -- exactly how franka_ik's
# own tests import it -- so no external path leaks into episode-viz's lockfile.
_FRANKA_IK_SRC = _SERVICE_ROOT.parents[1] / "libs" / "franka_ik" / "src"


@pytest.fixture(scope="module")
def mujoco_fk():
    """MuJoCo oracle: q -> (wrist_site position, wrist_site rotmat 3x3)."""
    if str(_FRANKA_IK_SRC) not in sys.path:
        sys.path.insert(0, str(_FRANKA_IK_SRC))
    try:
        import mujoco
        from franka_ik.mujoco_ik import MujocoIKSolver
    except ImportError as exc:
        pytest.skip(f"franka_ik FK oracle unavailable: {exc}")

    ik = MujocoIKSolver()

    def _fk(q):
        q = np.asarray(q, float)
        ik.data.qpos[ik.qpos_adr] = q
        mujoco.mj_forward(ik.model, ik.data)
        pos = ik.data.site_xpos[ik.site_id].copy()
        rot = ik.data.site_xmat[ik.site_id].reshape(3, 3).copy()
        return pos, rot

    return _fk


def test_home_pose_wrist_matches_mujoco(kin, mujoco_fk):
    """URDF FK of the flange frame == MuJoCo wrist_site FK, within 1e-3 m."""
    transforms = kin.joint_transforms(HOME_Q, gripper_width=0.08)
    assert "robot/fr3_link8" in transforms
    trans, rot = transforms["robot/fr3_link8"]
    assert trans.shape == (3,)
    assert rot.shape == (3, 3)

    mj_pos, _ = mujoco_fk(HOME_Q)
    assert np.linalg.norm(trans - mj_pos) < 1e-3
    # Not the trivial origin -- FK actually reached out into the workspace.
    assert np.linalg.norm(mj_pos) > 0.5


@pytest.mark.parametrize(
    "q",
    [
        HOME_Q,
        np.array([0.3, -0.4, 0.5, -1.6, 0.2, 1.2, -0.6]),
        np.zeros(7),
    ],
)
def test_flange_pose_matches_mujoco(kin, mujoco_fk, q):
    """Flange (fr3_hand) pose agrees with the MuJoCo wrist_site FK.

    The MuJoCo ``wrist_site`` sits at the FR3 flange (the ``fr3_hand`` frame),
    so both orientation *and* translation must match to the same sub-millimetre
    tolerance as the home-pose test -- not orientation alone.
    """
    trans, rot = kin.joint_transforms(q, gripper_width=None)["robot/fr3_hand"]
    mj_pos, mj_rot = mujoco_fk(q)
    # Rotation matrices are proper + orthonormal.
    assert np.allclose(rot @ rot.T, np.eye(3), atol=1e-6)
    assert np.linalg.det(rot) == pytest.approx(1.0, abs=1e-6)
    assert np.linalg.norm(rot - mj_rot) < 1e-3
    assert np.linalg.norm(trans - mj_pos) < 1e-3


def test_all_seven_arm_link_paths_present(kin):
    """The 7 movable arm links (+ base link0) are present as entity paths in
    both link_meshes() and joint_transforms(), keyed robot/fr3_link{i}."""
    meshes = kin.link_meshes()
    transforms = kin.joint_transforms(HOME_Q, gripper_width=0.04)
    for i in range(8):  # link0 (base) .. link7 (7 movable arm links)
        path = f"robot/fr3_link{i}"
        assert path in meshes, f"{path} missing from link_meshes"
        assert path in transforms, f"{path} missing from joint_transforms"
    # Every MeshRef points at a real visual mesh file on disk.
    for path, ref in meshes.items():
        assert ref.entity_path == path
        assert ref.mesh_file.exists(), f"{ref.mesh_file} does not exist"
        assert ref.mesh_file.suffix == ".dae"
        assert ref.origin_xyz.shape == (3,)
        assert ref.origin_rpy.shape == (3,)


def test_prismatic_finger_responds_to_gripper_width(kin):
    """The prismatic fingers translate with gripper_width; each finger opens by
    width/2, and width=None is treated as fully closed."""
    closed = kin.joint_transforms(HOME_Q, gripper_width=0.0)
    opened = kin.joint_transforms(HOME_Q, gripper_width=0.08)
    none_w = kin.joint_transforms(HOME_Q, gripper_width=None)

    lf_closed = closed["robot/fr3_leftfinger"][0]
    lf_open = opened["robot/fr3_leftfinger"][0]
    lf_none = none_w["robot/fr3_leftfinger"][0]

    # Each finger moves by width/2 = 0.04 m as the gripper opens 0 -> 0.08.
    assert np.linalg.norm(lf_open - lf_closed) == pytest.approx(0.04, abs=1e-6)
    # None behaves like fully closed.
    assert np.linalg.norm(lf_none - lf_closed) < 1e-9

    # Left and right fingers separate symmetrically (opposite directions).
    rf_closed = closed["robot/fr3_rightfinger"][0]
    rf_open = opened["robot/fr3_rightfinger"][0]
    span_closed = np.linalg.norm(lf_closed - rf_closed)
    span_open = np.linalg.norm(lf_open - rf_open)
    assert span_open - span_closed == pytest.approx(0.08, abs=1e-6)


def test_joint_transforms_reflect_joint_motion(kin):
    """Rotating joint 1 moves the downstream flange; a distinct q gives a
    distinct flange pose (FK is not returning a constant)."""
    a = kin.joint_transforms(HOME_Q, gripper_width=None)["robot/fr3_link8"][0]
    q2 = HOME_Q.copy()
    q2[0] += 0.5
    b = kin.joint_transforms(q2, gripper_width=None)["robot/fr3_link8"][0]
    assert np.linalg.norm(a - b) > 1e-2
