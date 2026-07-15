"""Tests for franka_policy.action_convert — Cartesian action -> q_target (§9).

Numeric logic (compute_pose_err, normalize_euler via franka_ik) runs without
skips.  The full action_to_q_target / IK direction + clamp checks need mujoco and
are guarded with importorskip; when mujoco is present they verify direction via
finite-difference FK and the per-step linear clamp at max_lin_delta=0.075.
"""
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

from action_convert import (  # noqa: E402
    compute_pose_err, action_to_q_target, action_to_pose7, action_to_pos_quat,
    rate_limit_gripper, euler_to_quat_xyzw, select_hold_target,
)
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


def test_zero_pose_err_gives_near_zero_q_delta(ik_mapper):
    ik, mapper = ik_mapper
    rs, cur_xyz = _robot_state(ik, HOME_Q)
    action7 = np.concatenate([rs["cartesian_position"], [0.0]])     # target == current
    out = action_to_q_target(action7, rs, ik, mapper)
    dq = out["q_target"] - HOME_Q
    # Only the stock nullspace creep remains; nowhere near the per-step clamp.
    assert np.max(np.abs(dq)) < ik.max_joint_delta  # < 0.2
    assert np.max(np.abs(dq)) < 0.1


def test_small_plus_x_target_moves_ee_plus_x(ik_mapper):
    ik, mapper = ik_mapper
    rs, cur_xyz = _robot_state(ik, HOME_Q)
    tgt_xyz = cur_xyz + np.array([0.02, 0.0, 0.0])                  # 2 cm +x, < clamp
    action7 = np.concatenate([tgt_xyz, [0.0, 0.0, 0.0], [0.0]])
    out = action_to_q_target(action7, rs, ik, mapper)
    moved = _fk_xyz(ik, out["q_target"]) - cur_xyz
    assert moved[0] > 0.0                                           # moved +x
    assert abs(moved[1]) < 0.01 and abs(moved[2]) < 0.01           # mostly pure +x


def test_huge_target_is_clamped_to_max_lin_delta(ik_mapper):
    ik, mapper = ik_mapper
    rs, cur_xyz = _robot_state(ik, HOME_Q)
    action7 = np.concatenate([cur_xyz + np.array([10.0, 0.0, 0.0]),
                              [0.0, 0.0, 0.0], [0.0]])              # absurd 10 m target
    # Direct clamp check on the reused IK path: the per-step cartesian delta the
    # mapper feeds the Jacobian is capped at max_lin_delta regardless of target.
    pose_err = compute_pose_err(rs["cartesian_position"], action7)
    cart_vel6 = ik.cartesian_delta_to_velocity(pose_err)
    delta = ik.cartesian_velocity_to_delta(cart_vel6)
    assert np.isclose(np.linalg.norm(delta[:3]), ik.max_lin_delta, atol=1e-9)
    # And the realized EE step stays within that bound (IK is approximate; slack).
    out = action_to_q_target(action7, rs, ik, mapper)
    moved = _fk_xyz(ik, out["q_target"]) - cur_xyz
    assert np.linalg.norm(moved) <= ik.max_lin_delta * 1.5


def test_gripper_invert(ik_mapper):
    ik, _ = ik_mapper
    from franka_ik import TeleopMapper
    rs, _ = _robot_state(ik, HOME_Q)
    action7 = np.concatenate([rs["cartesian_position"], [0.8]])     # grip target 0.8

    out_norm = action_to_q_target(action7, rs, ik, TeleopMapper(ik, gripper_invert=False))
    out_inv = action_to_q_target(action7, rs, ik, TeleopMapper(ik, gripper_invert=True))
    assert np.isclose(out_norm["gripper_width_pct"], 0.8, atol=1e-9)
    assert np.isclose(out_inv["gripper_width_pct"], 0.2, atol=1e-9)


def test_gripper_rate_limit_applies_through_action_to_q_target(ik_mapper):
    # A2 end-to-end: with gripper_max_delta the commanded gripper is clamped to
    # ±delta of the MEASURED gripper before the mapper's clip+invert. Measured 0.0,
    # target 0.8, delta 0.25 -> clamped to 0.25; invert=False keeps 0.25.
    ik, _ = ik_mapper
    from franka_ik import TeleopMapper
    rs, _ = _robot_state(ik, HOME_Q, grip=0.0)
    action7 = np.concatenate([rs["cartesian_position"], [0.8]])
    out = action_to_q_target(action7, rs, ik, TeleopMapper(ik, gripper_invert=False),
                             gripper_max_delta=0.25)
    assert np.isclose(out["gripper_width_pct"], 0.25, atol=1e-9)
    # Without the rate limit (None, legacy) the absolute target passes through.
    out_abs = action_to_q_target(action7, rs, ik, TeleopMapper(ik, gripper_invert=False))
    assert np.isclose(out_abs["gripper_width_pct"], 0.8, atol=1e-9)


# --------------------------------------------------------- rot6d action path
def _action10(xyz, rpy, grip):
    """Assemble a 10-dim policy action [xyz(3), rot6d(6), grip(1)]."""
    return np.concatenate([xyz, euler_xyz_to_rot6d(rpy), [grip]])


def test_action_to_pose7_decodes_rot6d_to_euler():
    # PURE (no mujoco): a 10-vec decodes to the [xyz, euler, grip] pose7 with the
    # original euler recovered and the gripper preserved as the last element.
    xyz = [0.4, 0.0, 0.3]
    rpy = [0.1, -0.2, 0.3]
    pose7 = action_to_pose7(_action10(xyz, rpy, 0.6), action_space="rot6d")
    assert pose7.shape == (7,)
    np.testing.assert_allclose(pose7[:3], xyz, atol=1e-9)
    np.testing.assert_allclose(pose7[3:6], rpy, atol=1e-6)
    assert np.isclose(pose7[6], 0.6, atol=1e-9)
    # euler path is the identity (first 7 elements).
    np.testing.assert_allclose(
        action_to_pose7(np.arange(7.0), action_space="euler"), np.arange(7.0))


def test_rot6d_zero_pose_err_gives_near_zero_q_delta(ik_mapper):
    ik, mapper = ik_mapper
    rs, cur_xyz = _robot_state(ik, HOME_Q, rpy=(0.1, -0.2, 0.3))
    # target == current pose, expressed in rot6d.
    action10 = _action10(cur_xyz, rs["cartesian_position"][3:6], 0.0)
    out = action_to_q_target(action10, rs, ik, mapper, action_space="rot6d")
    dq = out["q_target"] - HOME_Q
    assert np.max(np.abs(dq)) < 0.1            # only nullspace creep


def test_rot6d_small_plus_x_target_moves_ee_plus_x(ik_mapper):
    ik, mapper = ik_mapper
    rs, cur_xyz = _robot_state(ik, HOME_Q, rpy=(0.0, 0.0, 0.0))
    tgt_xyz = cur_xyz + np.array([0.02, 0.0, 0.0])             # 2 cm +x, < clamp
    action10 = _action10(tgt_xyz, [0.0, 0.0, 0.0], 0.0)
    out = action_to_q_target(action10, rs, ik, mapper, action_space="rot6d")
    moved = _fk_xyz(ik, out["q_target"]) - cur_xyz
    assert moved[0] > 0.0
    assert abs(moved[1]) < 0.01 and abs(moved[2]) < 0.01


# --------------------------------------------------- ee_z_offset (calibration)
def test_action_to_pose7_ee_z_offset_default_is_noop():
    # Default 0.0 leaves pose7 unchanged (back-compat with the un-offset call).
    action7 = np.array([0.4, 0.0, 0.3, 0.1, -0.2, 0.3, 0.6])
    pose7 = action_to_pose7(action7, action_space="euler")
    np.testing.assert_allclose(pose7, action7, atol=1e-9)


def test_action_to_pose7_ee_z_offset_shifts_z_only():
    # A positive offset raises the commanded z, leaving xy/euler/grip untouched.
    action7 = np.array([0.4, 0.0, 0.3, 0.1, -0.2, 0.3, 0.6])
    pose7 = action_to_pose7(action7, action_space="euler", ee_z_offset=0.01)
    expected = action7.copy()
    expected[2] += 0.01
    np.testing.assert_allclose(pose7, expected, atol=1e-9)
    # Also honored on the rot6d decode path.
    xyz = [0.4, 0.0, 0.3]
    rpy = [0.1, -0.2, 0.3]
    pose7_rot6d = action_to_pose7(_action10(xyz, rpy, 0.6), action_space="rot6d",
                                  ee_z_offset=0.01)
    assert np.isclose(pose7_rot6d[2], 0.31, atol=1e-9)


def test_action_to_q_target_ee_z_offset_default_is_noop(ik_mapper):
    ik, mapper = ik_mapper
    rs, cur_xyz = _robot_state(ik, HOME_Q)
    action7 = np.concatenate([rs["cartesian_position"], [0.0]])     # target == current
    out_default = action_to_q_target(action7, rs, ik, mapper)
    out_zero = action_to_q_target(action7, rs, ik, mapper, ee_z_offset=0.0)
    np.testing.assert_allclose(out_default["q_target"], out_zero["q_target"], atol=1e-12)


def test_action_to_q_target_ee_z_offset_raises_commanded_z(ik_mapper):
    # A positive ee_z_offset raises the commanded target -> the realized EE step
    # moves +z relative to the un-offset call (both otherwise identical).
    ik, mapper = ik_mapper
    rs, cur_xyz = _robot_state(ik, HOME_Q)
    action7 = np.concatenate([rs["cartesian_position"], [0.0]])     # target == current
    out_flat = action_to_q_target(action7, rs, ik, mapper)
    out_raised = action_to_q_target(action7, rs, ik, mapper, ee_z_offset=0.01)
    moved_flat = _fk_xyz(ik, out_flat["q_target"]) - cur_xyz
    moved_raised = _fk_xyz(ik, out_raised["q_target"]) - cur_xyz
    assert moved_raised[2] > moved_flat[2]


def test_action_to_pos_quat_ee_z_offset():
    # cartesian_pose path (does not route through action_to_pose7): offset must
    # be honored directly, default 0.0 a no-op.
    xyz = [0.4, 0.0, 0.3]
    action7 = np.array(xyz + [0.1, -0.2, 0.3, 0.6])
    xyz_default, _, _ = action_to_pos_quat(action7, action_space="euler")
    np.testing.assert_allclose(xyz_default, xyz, atol=1e-9)
    xyz_raised, _, _ = action_to_pos_quat(action7, action_space="euler", ee_z_offset=0.01)
    np.testing.assert_allclose(xyz_raised, [0.4, 0.0, 0.31], atol=1e-9)


def test_rot6d_gripper_passthrough_and_invert(ik_mapper):
    ik, _ = ik_mapper
    from franka_ik import TeleopMapper
    rs, cur_xyz = _robot_state(ik, HOME_Q, rpy=(0.0, 0.0, 0.0))
    action10 = _action10(cur_xyz, [0.0, 0.0, 0.0], 0.8)
    out_norm = action_to_q_target(action10, rs, ik, TeleopMapper(ik, gripper_invert=False),
                                  action_space="rot6d")
    out_inv = action_to_q_target(action10, rs, ik, TeleopMapper(ik, gripper_invert=True),
                                 action_space="rot6d")
    assert np.isclose(out_norm["gripper_width_pct"], 0.8, atol=1e-9)
    assert np.isclose(out_inv["gripper_width_pct"], 0.2, atol=1e-9)
