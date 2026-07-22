"""Tests for franka_policy.action_convert — Cartesian action -> q_target (§9).

Numeric logic (compute_pose_err, normalize_euler via franka_ik) runs without
skips.  The full action_to_q_target / IK direction + clamp checks need mujoco and
are guarded with importorskip; when mujoco is present they verify direction via
finite-difference FK and the per-step linear clamp at max_lin_delta=0.075.
"""
import json
import os
import sys

import numpy as np
import pytest

# Package modules under test (tests/ is sibling of franka_policy/ under src/).
_PKG = os.path.normpath(
    os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "src", "franka_policy")
)
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)
# Reuse the franka_ik IK exactly (do not fork the math): put its src on path.
_FRANKA_IK_SRC = os.path.normpath(os.path.join(
    os.path.dirname(os.path.realpath(__file__)),
    "..", "..", "..", "libs", "franka_ik", "src"))
if _FRANKA_IK_SRC not in sys.path:
    sys.path.insert(0, _FRANKA_IK_SRC)
_ROBOTIQ_SRC = os.path.normpath(os.path.join(
    os.path.dirname(os.path.realpath(__file__)),
    "..", "..", "..", "libs", "robotiq_conventions", "src"))
if _ROBOTIQ_SRC not in sys.path:
    sys.path.insert(0, _ROBOTIQ_SRC)

from action_convert import (  # noqa: E402
    compute_pose_err, action_to_q_target as _action_to_q_target,
    rate_limit_gripper, euler_to_quat_xyzw, select_hold_target,
    adapt_action_to_wrist_target, MEASURED_O_T_EE_TO_WRIST_TCP_SITE,
)
from config import MODEL_CONTRACTS  # noqa: E402
from robotiq_conventions import knuckle_rad_to_closed01  # noqa: E402
from rot6d import euler_xyz_to_rot6d  # noqa: E402


# A reasonable, non-singular FR3 posture inside all joint limits.
HOME_Q = np.array([0.0, -0.5, 0.0, -1.8, 0.0, 1.4, 0.7])


# ------------------------------------------------------------- pure pose_err
def test_pose_err_zero_when_target_equals_current():
    cur = [0.4, 0.0, 0.3, 0.1, -0.2, 0.3]
    err = compute_pose_err(cur, np.array(cur + [0.0]))
    np.testing.assert_allclose(err, np.zeros(6), atol=1e-9)


def test_pose_err_small_plus_x():
    cur = [0.4, 0.0, 0.3, 0.0, 0.0, 0.0]
    tgt = np.array([0.41, 0.0, 0.3, 0.0, 0.0, 0.0, 0.0])
    err = compute_pose_err(cur, tgt)
    assert np.isclose(err[0], 0.01, atol=1e-9)
    np.testing.assert_allclose(err[1:], np.zeros(5), atol=1e-9)


def test_pose_err_euler_wrap_at_pi():
    # current roll just below +pi, target just above -pi: the SHORT way is +0.1,
    # not ~-2pi. normalize_euler must collapse the seam.
    cur = [0.0, 0.0, 0.0, np.pi - 0.05, 0.0, 0.0]
    tgt = np.array([0.0, 0.0, 0.0, -np.pi + 0.05, 0.0, 0.0, 0.0])
    err = compute_pose_err(cur, tgt)
    assert np.isclose(err[3], 0.1, atol=1e-6)      # short way, wrap-safe
    assert -np.pi < err[3] <= np.pi


def test_pose_err_matches_droid_relative_rotation_not_euler_subtraction():
    # DROID's droid.misc.transformations.pose_diff computes rotation error as
    # R_target * R_source.inv(), then converts that relative rotation to xyz
    # Euler. Component-wise Euler subtraction is a tempting shortcut, but it is
    # wrong for general non-commuting wrist rotations and creates fixed offsets.
    from scipy.spatial.transform import Rotation

    cur = np.array([0.42, -0.11, 0.23, 0.2, -0.8, 1.1])
    tgt = np.array([0.44, -0.10, 0.20, -1.0, 0.6, -0.4, 0.5])
    err = compute_pose_err(cur, tgt)

    expected_rot = (
        Rotation.from_euler("xyz", tgt[3:6])
        * Rotation.from_euler("xyz", cur[3:6]).inv()
    ).as_euler("xyz")
    np.testing.assert_allclose(err[:3], tgt[:3] - cur[:3], atol=1e-12)
    np.testing.assert_allclose(err[3:], expected_rot, atol=1e-12)

    euler_sub = (tgt[3:6] - cur[3:6] + np.pi) % (2 * np.pi) - np.pi
    assert np.linalg.norm(err[3:] - euler_sub) > 1.0


# ------------------------------------------------------ A2 gripper rate-limit
def test_gripper_full_open_to_close_ramps_over_ticks():
    # PURE: full open (0.0) -> full close (1.0) cannot happen in one tick; it
    # ramps at most max_delta=0.25 per tick, reaching 1.0 in 4 ticks.
    measured, target, md = 0.0, 1.0, 0.25
    seq = []
    for _ in range(6):
        measured = rate_limit_gripper(target, measured, md)
        seq.append(measured)
    np.testing.assert_allclose(seq, [0.25, 0.5, 0.75, 1.0, 1.0, 1.0], atol=1e-9)


def test_gripper_full_close_to_open_ramps_down():
    # Symmetric the other way: 1.0 -> 0.0 ramps down at 0.25/tick.
    measured, target, md = 1.0, 0.0, 0.25
    seq = []
    for _ in range(5):
        measured = rate_limit_gripper(target, measured, md)
        seq.append(measured)
    np.testing.assert_allclose(seq, [0.75, 0.5, 0.25, 0.0, 0.0], atol=1e-9)


def test_gripper_small_move_passes_unclamped():
    # A change within ±max_delta is passed through exactly (no rate limiting).
    assert rate_limit_gripper(0.55, 0.5, 0.25) == pytest.approx(0.55)
    assert rate_limit_gripper(0.3, 0.5, 0.25) == pytest.approx(0.3)
    # Boundary: exactly max_delta away is allowed in full.
    assert rate_limit_gripper(0.75, 0.5, 0.25) == pytest.approx(0.75)


# --------------------------------------------- HOLD-target selection (Change 1)
def test_select_hold_target_before_first_action_uses_measured_q():
    # Policy running, but no live target published yet this episode (fresh
    # start) -> legacy measured-q HOLD.
    measured_q = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
    assert select_hold_target(True, None, measured_q) == measured_q


def test_select_hold_target_mid_episode_uses_last_commanded():
    # Policy running AND a live target already went out this episode (a buffer
    # underrun) -> hold the LAST COMMANDED target, not measured q (DROID/
    # polymetis parity -- fixes the mid-episode stutter).
    measured_q = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
    last_cmd_q = [0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3]
    assert select_hold_target(True, last_cmd_q, measured_q) == last_cmd_q


def test_select_hold_target_when_stopped_uses_measured_q_even_with_stale_last_cmd():
    # Policy NOT running (stopped) -> always measured-q HOLD, even if a stale
    # last-commanded target is still lying around (must never be replayed).
    measured_q = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
    stale_last_cmd_q = [9.0, 9.0, 9.0, 9.0, 9.0, 9.0, 9.0]
    assert select_hold_target(False, stale_last_cmd_q, measured_q) == measured_q


# ---------------------------------------------------- A4 euler<->quat helper
def test_euler_to_quat_round_trip():
    # PURE (scipy): euler -> quat -> euler recovers the original angles (xyz conv).
    from scipy.spatial.transform import Rotation
    for rpy in ([0.1, -0.2, 0.3], [0.0, 0.0, 0.0], [-1.2, 0.4, 2.5]):
        quat = euler_to_quat_xyzw(rpy)             # [x, y, z, w]
        assert quat.shape == (4,)
        assert np.isclose(np.linalg.norm(quat), 1.0, atol=1e-9)   # unit quaternion
        back = Rotation.from_quat(quat).as_euler("xyz")
        np.testing.assert_allclose(back, rpy, atol=1e-9)


# ------------------------------------------------------------- IK (mujoco)
@pytest.fixture(scope="module")
def ik_mapper():
    pytest.importorskip("mujoco")
    from franka_ik import MujocoIKSolver, TeleopMapper
    ik = MujocoIKSolver()
    return ik, TeleopMapper(ik, control_hz=15)


def _fk_xyz(ik, q):
    """Forward-kinematics EE (wrist_site) world position for joint vector q."""
    import mujoco
    ik.data.qpos[ik.qpos_adr] = q
    mujoco.mj_forward(ik.model, ik.data)
    return np.array(ik.data.site_xpos[ik.site_id])


def _robot_state(ik, q, rpy=(0.0, 0.0, 0.0), grip=0.0):
    cur_xyz = _fk_xyz(ik, q)
    return {
        "cartesian_position": np.concatenate([cur_xyz, np.asarray(rpy, float)]),
        "joint_positions": np.asarray(q, float),
        "joint_velocities": np.zeros(7),
        "gripper_position": float(grip),
    }, cur_xyz


# --------------------------------------------------------- rot6d action path
def _action10(xyz, rpy, grip):
    """Assemble a 10-dim policy action [xyz(3), rot6d(6), grip(1)]."""
    return np.concatenate([xyz, euler_xyz_to_rot6d(rpy), [grip]])


# -------------------------------------------- Task 3 contract/frame adapter
@pytest.mark.parametrize("contract_name", ["droid_ft5", "fr3_station_rot6d10"])
def test_contract_action_decode_preserves_closed01_and_maps_target(contract_name):
    contract = MODEL_CONTRACTS[contract_name]
    xyz = np.array([0.42, -0.13, 0.27])
    rpy = np.array([0.2, -0.4, 0.7])
    action = _action10(xyz, rpy, 1.4)

    wrist_target, closed01 = adapt_action_to_wrist_target(contract, action)

    measured_target = np.eye(4)
    measured_target[:3, :3] = pytest.importorskip(
        "scipy.spatial.transform"
    ).Rotation.from_euler("xyz", rpy).as_matrix()
    measured_target[:3, 3] = xyz + [0.0, 0.0, contract.ee_z_offset_m]
    expected = measured_target
    if contract.action_pose_frame == "measured_o_t_ee":
        expected = measured_target @ MEASURED_O_T_EE_TO_WRIST_TCP_SITE
    np.testing.assert_allclose(wrist_target, expected, atol=1e-12)
    assert closed01 == pytest.approx(1.0)


@pytest.mark.parametrize("contract_name", ["droid_ft5", "fr3_station_rot6d10"])
def test_contract_action_rejects_wrong_shape_and_nonfinite(contract_name):
    contract = MODEL_CONTRACTS[contract_name]
    with pytest.raises(ValueError, match="shape"):
        adapt_action_to_wrist_target(contract, np.zeros(9))
    bad = _action10([0.4, 0.0, 0.3], [0.0, 0.0, 0.0], 0.5)
    bad[2] = np.nan
    with pytest.raises(ValueError, match="finite"):
        adapt_action_to_wrist_target(contract, bad)
    degenerate_rot6d = np.zeros(10)
    with pytest.raises(ValueError, match="degenerate rot6d"):
        adapt_action_to_wrist_target(contract, degenerate_rot6d)


def test_derived_transform_matches_every_golden_frame():
    from franka_ik import QPIKSolver
    from scipy.spatial.transform import Rotation

    fixture_path = os.path.join(
        os.path.dirname(os.path.realpath(__file__)),
        "fixtures",
        "fr3_station_rot6d10_golden.json",
    )
    with open(fixture_path, encoding="utf-8") as fixture_file:
        frames = json.load(fixture_file)["frames"]
    solver = QPIKSolver(site_name="wrist_tcp_site")
    for frame in frames:
        measured_pose = np.asarray(frame["inputs"]["cartesian_position"], dtype=float)
        measured = np.eye(4)
        measured[:3, :3] = Rotation.from_euler(
            "xyz", measured_pose[3:]
        ).as_matrix()
        measured[:3, 3] = measured_pose[:3]
        fk_position, fk_euler = solver.forward_kinematics(
            frame["inputs"]["joint_positions"]
        )
        fk = np.eye(4)
        fk[:3, :3] = Rotation.from_euler("xyz", fk_euler).as_matrix()
        fk[:3, 3] = fk_position
        candidate = np.linalg.inv(measured) @ fk
        translation_residual = np.linalg.norm(
            candidate[:3, 3]
            - MEASURED_O_T_EE_TO_WRIST_TCP_SITE[:3, 3]
        )
        rotation_residual = (
            Rotation.from_matrix(candidate[:3, :3])
            * Rotation.from_matrix(
                MEASURED_O_T_EE_TO_WRIST_TCP_SITE[:3, :3].copy()
            ).inv()
        ).magnitude()
        assert translation_residual <= 0.002
        assert rotation_residual <= 0.01


@pytest.mark.parametrize("contract_name", ["droid_ft5", "fr3_station_rot6d10"])
def test_raw_knuckle_is_normalized_immediately_before_rate_limit(contract_name, ik_mapper):
    # Both contracts always emit a closed01 action axis. Raw feedback 0.4 rad is
    # closed01=0.5, so target 1.0 with max delta 0.25 rates to 0.75 and hardware
    # egress (gripper_invert=True) publishes width_percent=0.25.
    ik, _ = ik_mapper
    from franka_ik import TeleopMapper

    contract = MODEL_CONTRACTS[contract_name]
    rs, cur_xyz = _robot_state(ik, HOME_Q)
    wrist_target, closed01 = adapt_action_to_wrist_target(
        contract, _action10(cur_xyz, [0.0, 0.0, 0.0], 1.0)
    )
    out = _action_to_q_target(
        wrist_target,
        closed01,
        measured_knuckle_rad=0.4,
        robot_state=rs,
        ik=ik,
        mapper=TeleopMapper(ik, gripper_invert=True),
        gripper_max_delta=0.25,
        gripper_invert=True,
    )
    assert knuckle_rad_to_closed01(0.4) == pytest.approx(0.5)
    assert out["gripper_closed01"] == pytest.approx(0.75)
    assert out["gripper_width_pct"] == pytest.approx(0.25)


def test_recorded_measured_target_adapts_to_independent_wrist_fk():
    from franka_ik import QPIKSolver
    from scipy.spatial.transform import Rotation

    fixture_path = os.path.join(
        os.path.dirname(os.path.realpath(__file__)),
        "fixtures",
        "fr3_station_rot6d10_golden.json",
    )
    with open(fixture_path, encoding="utf-8") as fixture_file:
        frame = json.load(fixture_file)["frames"][0]
    measured_pose = np.asarray(frame["inputs"]["cartesian_position"], dtype=float)
    measured_action = _action10(
        measured_pose[:3],
        measured_pose[3:],
        0.5,
    )
    adapted, _ = adapt_action_to_wrist_target(
        MODEL_CONTRACTS["fr3_station_rot6d10"], measured_action
    )

    solver = QPIKSolver(site_name="wrist_tcp_site")
    fk_position, fk_euler = solver.forward_kinematics(
        frame["inputs"]["joint_positions"]
    )
    independent_fk = np.eye(4)
    independent_fk[:3, :3] = Rotation.from_euler(
        "xyz", fk_euler
    ).as_matrix()
    independent_fk[:3, 3] = fk_position
    np.testing.assert_allclose(
        adapted[:3, 3], independent_fk[:3, 3], atol=0.002
    )
    rotation_residual = (
        Rotation.from_matrix(adapted[:3, :3])
        * Rotation.from_matrix(independent_fk[:3, :3]).inv()
    ).magnitude()
    assert rotation_residual <= 0.01

    adapted_pose6 = np.concatenate([
        adapted[:3, 3],
        Rotation.from_matrix(adapted[:3, :3]).as_euler("xyz"),
    ])
    independent_fk_pose6 = np.concatenate([fk_position, fk_euler])
    np.testing.assert_allclose(
        compute_pose_err(independent_fk_pose6, adapted_pose6),
        np.zeros(6),
        atol=2e-7,
    )
