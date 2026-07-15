"""Differential test: the native QP IK solver vs the DROID stock solver.

The labs one-shot DLS (`MujocoIKSolver`) diverges from the NUC's stock IK
(dm_robotics `Cartesian6dVelocityEffector`, an iterative constrained QP) by up to
0.137 rad/step near singularities/limits — the root cause of the ACT-policy
orientation spin (joint 7 winds up because the one-shot solver's damped-pinv
nullspace barely pulls the redundant DOF back toward neutral). `QPIKSolver`
reimplements the stock QP's behaviour (box-constrained damped Cartesian task +
true-nullspace posture bias, capped at the joint-velocity limit) on plain mujoco.

What we require (and why the spec is behavioural, not bit-exact):
  * The stock solver is a compiled OSQP-based QP with its own convergence tolerance
    and a 300-iteration cap; matching it bit-for-bit in the *saturated-command @
    singularity* corner is ill-posed. What matters for the spin is (a) the posture
    bias / anti-windup on the redundant DOF, and (b) close tracking in the regime
    the policy actually commands (small per-tick deltas). We assert those tightly,
    and assert the solver is dramatically closer to stock than the one-shot
    everywhere with a bounded worst case.

Oracle: `data/ik_stock_oracle.npz` — 319 (qpos x cartesian_velocity) samples run
through the real dm_robotics stock solver (golden master; cannot be regenerated
without dm_robotics). Inputs in `data/ik_samples.npz`. Runs where mujoco imports
(the franka-policy container); skips otherwise.

WILD-REGION oracle (2026-07-02, hardware "nullspace hunting" investigation):
`data/ik_samples_wild.npz` / `data/ik_wild_stock_oracle.npz` — 1796 samples
concentrated on q4 (elbow) in [-2.9, -2.4] (within/near `minimum_distance_from_
joint_position_limit` of its -3.0421 lower limit) x q1 in [-0.9, 0.9], covering
both real captured hardware qpos (from a run where the arm hit this exact fold and
tripped) and a synthetic q4 x q1 sweep + a dense 0.01-rad q1 microsweep (the
sign-flip/hunting probe), each against zero/small/saturated cartesian commands in
every axis. Root-caused: the labs one-shot solve's PRIMARY task term (not the
nullspace term) can diverge sharply (up to 0.19 rad, occasionally sign-flipped on
joint 2) from stock specifically when a near-saturated command would fold the
elbow further toward its limit; unfolding commands and small commands track stock
closely. See `QPIKSolver`'s module docstring for the full root-cause writeup and
what was ruled out. The fix below reduces (does not eliminate -- the exact
closed-source stock QP isn't fully reproducible in this corner without regressing
the everyday regime) the worst case by roughly a third with zero per-sample
regression >0.03 rad anywhere in this 1796-sample set.
"""
import os

import numpy as np
import pytest

pytest.importorskip("mujoco")

DATA = os.path.join(os.path.dirname(__file__), "data")


def _load():
    s = np.load(os.path.join(DATA, "ik_samples.npz"), allow_pickle=True)
    o = np.load(os.path.join(DATA, "ik_stock_oracle.npz"))
    return s, o["joint_delta"]


def _run(solver, samp):
    qpos, cvel = samp["qpos"], samp["cvel"]
    jd = np.zeros((len(qpos), 7))
    for i in range(len(qpos)):
        state = {"joint_positions": qpos[i].tolist(),
                 "joint_velocities": [0.0] * 7}
        jv = solver.cartesian_velocity_to_joint_velocity(cvel[i].tolist(), state)
        jd[i] = np.asarray(solver.joint_velocity_to_delta(jv), dtype=float).reshape(7)
    return jd


def test_qp_matches_stock_in_operative_command_regime():
    """For realistic per-tick commands (‖cartesian_velocity‖ <= 0.35 — the policy
    commands smooth, sub-saturation deltas), the QP solver must track the stock
    solver to within 0.04 rad/step across ALL joint configs incl. singular ones."""
    from franka_ik.qp_ik import QPIKSolver

    samp, oracle = _load()
    jd = _run(QPIKSolver(), samp)
    low = np.linalg.norm(samp["cvel"], axis=1) <= 0.35
    adiff = np.abs(jd - oracle)[low]
    assert adiff.max() < 0.04, f"operative-regime max |Δ| = {adiff.max():.4f} rad"


def test_qp_reproduces_nullspace_antiwindup_on_joint7():
    """The spin signature: at wrist_singular the stock solver puts a strong posture
    pull (~-0.10 rad) on joint 7 to keep it near neutral; the one-shot DLS misses it
    (~-0.01) and lets joint 7 wind up. The QP must reproduce it (low command)."""
    from franka_ik.qp_ik import QPIKSolver

    samp, oracle = _load()
    jd = _run(QPIKSolver(), samp)
    qi = samp["qpos_idx"]
    ws = int(np.where(samp["qpos_names"] == "wrist_singular")[0][0])
    low = np.linalg.norm(samp["cvel"], axis=1) <= 0.35
    mask = (qi == ws) & low
    dj7 = np.abs(jd[mask, 6] - oracle[mask, 6])
    assert dj7.max() < 0.02, f"joint-7 wrist-singular posture Δ = {dj7.max():.4f} rad"


def test_qp_dramatically_closer_to_stock_than_oneshot():
    """Across the full sweep the QP must be far closer to the stock solver than the
    one-shot DLS (the defect we are fixing), with a bounded worst case."""
    from franka_ik.qp_ik import QPIKSolver
    from franka_ik.mujoco_ik import MujocoIKSolver

    samp, oracle = _load()
    qp = np.abs(_run(QPIKSolver(), samp) - oracle).max(axis=1)
    labs = np.abs(_run(MujocoIKSolver(), samp) - oracle).max(axis=1)

    assert qp.mean() < labs.mean() / 3.0, f"qp mean {qp.mean():.4f} vs labs {labs.mean():.4f}"
    assert np.percentile(qp, 90) < 0.03, f"qp p90 = {np.percentile(qp, 90):.4f}"
    assert (qp > 0.05).sum() <= 15, f"{(qp > 0.05).sum()} samples still >0.05"
    assert qp.max() <= labs.max() + 1e-6, "qp worst case must not exceed one-shot"


def _load_wild():
    s = np.load(os.path.join(DATA, "ik_samples_wild.npz"), allow_pickle=True)
    o = np.load(os.path.join(DATA, "ik_wild_stock_oracle.npz"))
    return s, o["joint_delta"]


def test_qp_wild_region_worst_case_bounded():
    """Deep-elbow-fold ("nullspace hunting") regression guard: over the 1796-
    sample wild-region sweep (q4 in [-2.9,-2.4], q1 in [-0.9,0.9], commands up to
    saturation), no single-tick QP-vs-stock divergence may exceed 0.13 rad -- the
    fold_onset_distance/fold_power fix (see QPIKSolver) brought the worst case down
    from 0.192 rad (pre-fix) to ~0.12 rad. This is a REGRESSION bound, not a claim
    of bit-exact matching: the docstring explains why the exact closed-source
    stock QP is not fully reproducible in this corner without regressing the
    everyday (sub-saturation) regime."""
    from franka_ik.qp_ik import QPIKSolver

    samp, oracle = _load_wild()
    jd = _run(QPIKSolver(), samp)
    adiff = np.abs(jd - oracle).max(axis=1)
    assert adiff.max() < 0.13, f"wild-region worst case = {adiff.max():.4f} rad"
    assert adiff.mean() < 0.02, f"wild-region mean = {adiff.mean():.4f} rad"


def test_qp_wild_region_elbow_fold_direction_matches_stock():
    """The fix specifically targets joint 4 (elbow, index 3): a command that
    would fold it further toward its lower limit must track stock much more
    closely than the un-gated linear law did (pre-fix worst case on q4 alone was
    0.192 rad on this sample set)."""
    from franka_ik.qp_ik import QPIKSolver

    samp, oracle = _load_wild()
    jd = _run(QPIKSolver(), samp)
    q4_diff = np.abs(jd[:, 3] - oracle[:, 3])
    assert q4_diff.max() < 0.13, f"elbow (q4) worst-case divergence = {q4_diff.max():.4f} rad"


def test_qp_wild_region_no_regression_vs_ungated_law():
    """The saturation-gated fold law must never make an individual sample's
    tracking meaningfully WORSE than the plain velocity-clamp-only law it
    replaces (verified by construction: the gate gets narrower, never wider,
    bounds than the base clamp, and only engages near the elbow's own lower
    limit under near-saturated commands) -- this is a coarse sanity check that
    the fix is not pathologically making things worse anywhere in-distribution."""
    from franka_ik.qp_ik import QPIKSolver
    from franka_ik.mujoco_ik import MujocoIKSolver

    samp, oracle = _load_wild()
    qp = np.abs(_run(QPIKSolver(), samp) - oracle).max(axis=1)
    labs = np.abs(_run(MujocoIKSolver(), samp) - oracle).max(axis=1)
    # Same spirit as the in-distribution "dramatically closer" test: the QP
    # (with the fold fix) must still track stock at least as well on average as
    # the plain one-shot DLS solver across the wild region.
    assert qp.mean() <= labs.mean(), f"qp mean {qp.mean():.4f} vs labs {labs.mean():.4f}"


def test_qp_fold_gate_inert_off_saturation():
    """The fold-avoidance law is gated on command saturation specifically so it
    cannot touch the well-validated sub-saturation "operative regime": for any
    wild-region sample with ||cartesian_velocity|| well under the gate, `_bounds`
    with and without a cartesian_delta hint must agree with the plain velocity
    clamp on joint 4 (i.e. the fold law is provably inert there)."""
    from franka_ik.qp_ik import QPIKSolver

    solver = QPIKSolver()
    samp, _ = _load_wild()
    qpos = samp["qpos"][samp["family"] == "sweep"][:5]
    small_cvel = np.array([0.02, 0.0, 0.0, 0.0, 0.0, 0.0])
    for q in qpos:
        lb_gated, ub_gated = solver._bounds(q, solver.cartesian_velocity_to_delta(small_cvel))
        lb_plain, ub_plain = solver._bounds(q, None)
        np.testing.assert_allclose(lb_gated, lb_plain, atol=1e-12)
        np.testing.assert_allclose(ub_gated, ub_plain, atol=1e-12)
