"""Tests for franka_ik.mujoco_ik.MujocoIKSolver — the py3.12 modern-mujoco
replacement for the legacy dm_robotics DROID stock IK.

These assert the drop-in interface TeleopMapper relies on: model loads, the site
Jacobian is 6x7, cartesian velocity produces correctly-directed EE motion (via
finite-difference FK), zero command -> zero joint delta (modulo nullspace), the
per-joint +/- max_joint_delta clamp holds, the joint-velocity round-trip returns
rad deltas within +/- max_joint_delta, and gripper scaling matches stock.

Run (fresh env with modern mujoco):
    conda create -n franka-vr-ik -y python=3.11 "numpy<2" pytest
    conda run -n franka-vr-ik pip install mujoco
    conda run -n franka-vr-ik python -m pytest tests/test_mujoco_ik.py -v
"""
import os
import sys

import numpy as np
import pytest

# Make the franka_vr package importable when running pytest from the package
# root (tests/ is a sibling of franka_vr/ under src/).
_SRC = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "src"))
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)

import mujoco  # noqa: E402

from franka_ik.mujoco_ik import MujocoIKSolver  # noqa: E402


# A reasonable, non-singular FR3 posture inside all joint limits.
HOME_Q = np.array([0.0, -0.5, 0.0, -1.8, 0.0, 1.4, 0.7])


@pytest.fixture(scope="module")
def ik():
    return MujocoIKSolver()


def _ee_pos(ik, q):
    """Forward-kinematics position of the controlled wrist site at posture q."""
    ik.data.qpos[ik.qpos_adr] = q
    mujoco.mj_forward(ik.model, ik.data)
    return ik.data.site_xpos[ik.site_id].copy()


def _robot_state(q):
    return {"joint_positions": np.asarray(q, dtype=float), "joint_velocities": np.zeros(7)}


def test_model_loads(ik):
    # fr3.xml loaded cleanly: 7 actuated hinge joints, the wrist site resolved.
    assert ik.model.nq == 7
    assert ik.model.nv == 7
    assert ik.site_id >= 0
    assert tuple(ik.joint_ids.tolist()) == tuple(range(7))
    assert ik.control_hz == 15


def test_constants_match_stock(ik):
    assert np.allclose(ik.relative_max_joint_delta, [0.2] * 7)
    assert ik.max_joint_delta == 0.2
    assert ik.max_gripper_delta == 0.25
    assert ik.max_lin_delta == 0.075
    assert ik.max_rot_delta == 0.15
    assert ik.regularization_weight == 1e-2
    assert ik.nullspace_gain == pytest.approx(0.025)


def test_jacobian_is_6x7(ik):
    J = ik._site_jacobian(HOME_Q)
    assert J.shape == (6, 7)
    # Non-degenerate at a sane posture.
    assert np.linalg.matrix_rank(J) == 6


def test_cartesian_velocity_to_delta_scaling(ik):
    # Unit lin/rot are scaled by max_lin_delta / max_rot_delta.
    d = ik.cartesian_velocity_to_delta([1, 0, 0, 0, 0, 0])
    assert d[0] == pytest.approx(0.075)
    d = ik.cartesian_velocity_to_delta([0, 0, 0, 0, 1, 0])
    assert d[4] == pytest.approx(0.15)
    # Over-unit input is normalized before scaling: norm of lin part == max_lin_delta.
    d = ik.cartesian_velocity_to_delta([3, 4, 0, 0, 0, 0])
    assert np.linalg.norm(d[:3]) == pytest.approx(0.075)


@pytest.mark.parametrize("axis", [0, 1, 2])
def test_plus_axis_moves_ee_that_axis(ik, axis):
    """A +axis cartesian velocity yields nonzero joint motion whose FK EE
    displacement is dominantly along +axis (sign + direction sanity)."""
    v = [0.0] * 6
    v[axis] = 1.0
    jv = ik.cartesian_velocity_to_joint_velocity(v, _robot_state(HOME_Q))
    jd = ik.joint_velocity_to_delta(jv)

    assert np.linalg.norm(jd) > 1e-4  # nonzero joint motion

    dx = _ee_pos(ik, HOME_Q + jd) - _ee_pos(ik, HOME_Q)
    assert dx[axis] > 0.0                       # correct sign
    assert np.argmax(np.abs(dx)) == axis        # dominant along the commanded axis


def test_zero_velocity_zero_delta_modulo_nullspace(ik):
    # At q == q_ref (the [0]*7 nullspace reference) the nullspace bias vanishes,
    # so a zero cartesian command produces ~zero joint delta.
    jv = ik.cartesian_velocity_to_joint_velocity([0, 0, 0, 0, 0, 0], _robot_state(np.zeros(7)))
    jd = ik.joint_velocity_to_delta(jv)
    assert np.max(np.abs(jd)) < 1e-9

    # Away from the reference posture, the only residual motion is the bounded
    # nullspace creep toward [0]*7 (faithful to the stock idle-drift behavior).
    jv2 = ik.cartesian_velocity_to_joint_velocity([0, 0, 0, 0, 0, 0], _robot_state(HOME_Q))
    jd2 = ik.joint_velocity_to_delta(jv2)
    bound = ik.nullspace_gain * np.max(np.abs(HOME_Q)) + 1e-9
    assert np.max(np.abs(jd2)) <= bound


def test_per_joint_clamp_respected(ik):
    # A saturating command in every cartesian dof must still respect |dq_i| <= 0.2.
    jv = ik.cartesian_velocity_to_joint_velocity([10, 10, 10, 10, 10, 10], _robot_state(HOME_Q))
    jd = ik.joint_velocity_to_delta(jv)
    assert np.all(np.abs(jd) <= ik.max_joint_delta + 1e-9)
    # And it actually reaches the clamp on the most-loaded joint.
    assert np.max(np.abs(jd)) == pytest.approx(ik.max_joint_delta, abs=1e-6)


def test_roundtrip_returns_rad_deltas_within_clamp(ik):
    # joint_velocity_to_delta(cartesian_velocity_to_joint_velocity(v, rs)) must
    # return the per-step joint delta in rad, every component within +/- 0.2.
    rng = np.random.default_rng(0)
    for _ in range(20):
        v = rng.uniform(-2.0, 2.0, size=6)
        jv = ik.cartesian_velocity_to_joint_velocity(v, _robot_state(HOME_Q))
        jd = ik.joint_velocity_to_delta(jv)
        assert jd.shape == (7,)
        assert np.all(np.abs(jd) <= ik.max_joint_delta + 1e-9)


def test_normalized_joint_velocity_range(ik):
    # cartesian_velocity_to_joint_velocity returns the NORMALIZED joint velocity
    # (= joint_delta / max_joint_delta), so |jv_i| <= 1 given the per-joint clamp.
    jv = ik.cartesian_velocity_to_joint_velocity([10, 10, 10, 10, 10, 10], _robot_state(HOME_Q))
    assert jv.shape == (7,)
    assert np.all(np.abs(jv) <= 1.0 + 1e-9)


def test_joint_limit_avoidance_caps_toward_limit(ik):
    # Within the 0.3 rad buffer of a limit, a delta driving the joint toward the
    # limit is capped at velocity_scale * remaining_distance (never crosses), and
    # an unrelated joint far from its limits is left untouched.
    upper = ik.joint_range[0, 1]
    q = HOME_Q.copy()
    q[0] = upper - 0.05  # 0.05 rad below the upper limit, inside the buffer
    dist = upper - q[0]

    raw = np.zeros(7)
    raw[0] = 0.2      # would blow past the limit
    raw[3] = 0.1      # joint 4 is mid-range -> untouched
    capped = ik._apply_joint_limits(raw, q)

    assert capped[0] == pytest.approx(ik.joint_position_limit_velocity_scale * dist)
    assert q[0] + capped[0] < upper                  # never crosses
    assert capped[3] == pytest.approx(0.1)           # far-from-limit joint untouched

    # Moving away from the nearby limit is not penalized.
    raw_away = np.zeros(7)
    raw_away[0] = -0.2
    assert ik._apply_joint_limits(raw_away, q)[0] == pytest.approx(-0.2)


def test_solve_respects_limit_through_full_pipeline(ik):
    # End to end: starting just inside the upper-limit buffer, no saturating
    # command can push the joint past the limit.
    upper = ik.joint_range[0, 1]
    q = HOME_Q.copy()
    q[0] = upper - 0.05
    jv = ik.cartesian_velocity_to_joint_velocity([10, 10, 10, 10, 10, 10], _robot_state(q))
    jd = ik.joint_velocity_to_delta(jv)
    assert q[0] + jd[0] <= upper


def test_gripper_scaling(ik):
    assert ik.gripper_velocity_to_delta(0.5) == pytest.approx(0.125)
    assert ik.gripper_velocity_to_delta(1.0) == pytest.approx(0.25)
    # Over-unit magnitude is normalized to +/- max_gripper_delta.
    assert ik.gripper_velocity_to_delta(2.0) == pytest.approx(0.25)
    assert ik.gripper_velocity_to_delta(-2.0) == pytest.approx(-0.25)
    assert ik.gripper_velocity_to_delta(0.0) == pytest.approx(0.0)


def test_robot_model_arg_ignored():
    # Constructor parity with the stock/pinocchio solvers: robot_model accepted+ignored.
    ik2 = MujocoIKSolver(robot_model="ignored")
    assert ik2.control_hz == 15
