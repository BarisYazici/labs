"""Native constrained-QP IK solver — faithful to the DROID stock solver.

`MujocoIKSolver` (the labs default) resolves Cartesian-velocity -> joint-delta with
a ONE-SHOT damped least squares plus a single damped-pinv nullspace projection and
a post-hoc joint-limit clip.  The DROID NUC ran `DROID_IK=stock`, i.e. the
dm_robotics `Cartesian6dVelocityEffector` — an ITERATIVE, box-CONSTRAINED
hierarchical least-squares QP.  An offline A/B (see tests/test_qp_ik.py) showed the
two diverge by up to 0.137 rad/step near singularities/limits, with a systematic
~0.10 rad joint-7 offset in the wrist-singular regime — the root cause of the
ACT-policy orientation spin (joint 7 winds to its limit).

`QPIKSolver` reproduces the stock solver's BEHAVIOUR on plain `mujoco` (no
dm_control / dm_robotics), so it is a drop-in replacement (subclass of
`MujocoIKSolver`; only `_solve_joint_delta` changes).  It solves, in ONE bounded
least-squares (`scipy.optimize.lsq_linear`):

    min_dq  ‖J dq - v‖²  +  reg‖dq‖²  +  w_ns‖dq - v2‖²
    s.t.    lb <= dq <= ub

where
  * v  = cartesian_delta (already normalized + scaled by max_lin/rot, as stock),
  * reg = regularization_weight (stock DLS damping, 1e-2),
  * v2 = nullspace_gain·(q_ref - q) is the secondary (nullspace) posture bias, and
  * [lb, ub] is the intersection of the per-step joint-velocity clamp and the
    joint-position-limit velocity scaling (active within `min_distance` of a limit).

The box constraints COUPLE across joints (unlike the one-shot clip), and w_ns lets
the nullspace bias act with the full (undamped) strength the stock QP applies in the
task nullspace — the two effects that the one-shot solver misses.

Real-time: IK runs at control_hz (15 Hz, ~66 ms/tick), NOT the 1 kHz impedance
loop, and a solve is ~0.2 ms — comfortably RT. QP is the only IK backend (see
policy_inference_node / vr_teleop_node construction of QPIKSolver directly).

Deep-elbow-fold "nullspace hunting" fix (2026-07-02)
-----------------------------------------------------
Hardware symptom: with the target near the robot base, joint 4 (elbow) folds to
within `minimum_distance_from_joint_position_limit` (0.3 rad) of its LOWER limit
(-3.0421 rad), and the arm visibly hunts left-right. Root-caused via an offline
oracle sweep against the real dm_robotics solver (see tests/test_qp_ik.py's
wild-region cases, q4 in [-2.9,-2.4]): the divergence is concentrated in the
PRIMARY Cartesian-task solve (`dq_p`, not the nullspace term) and is asymmetric in
command direction -- a command that would fold q4 further toward its limit
diverges from stock by up to ~0.19 rad (occasionally flipping the sign of joint
2's response too), while a command that unfolds q4 tracks stock to <0.01 rad.

Two plausible mechanisms were tested and RULED OUT: (1) numerical instability of
the undamped pinv(J) nullspace projection near a singularity -- a dense microsweep
(0.01 rad steps) shows the QP's nullspace term varies smoothly with zero sign
flips; the true near-null direction of J at these configs is dominated by q1/q3,
not q2/q4. (2) OSQP-style warm-start branch ambiguity in the primary QP -- both
hierarchies are STRICTLY convex (reg > 0 / identity Hessian), so a correctly
converged QP has a unique solution independent of warm start; adding a temporal
warm-start bias to the primary solve was tried and made wild-region tracking
WORSE (mean |delta| roughly 6x), confirming this isn't branch multiplicity.

What DOES help, without regressing the well-validated sub-saturation "operative
regime" tests below: making joint 4's own lower-limit-approach velocity cap kick
in earlier and fall off faster (see `_bounds`), but ONLY when the command is near
saturation (`fold_saturation_gate` of max_lin/rot_delta) -- exactly the corner
implicated on hardware (target near the base -> deep fold -> large corrective
commands). Gating on saturation leaves ordinary small-command tracking, and every
other joint/config, byte-identical to before -- an exhaustive parameter sweep
confirms an UNgated tightening trades directly against the everyday regime instead
of only fixing the pathological corner. This does not fully close the gap to the
exact (closed-source, OSQP-based) stock QP in that corner, but cuts the
worst-case wild-region divergence by roughly a third and removes the largest,
sign-flipping single-tick jumps that read as "hunting".
"""
from __future__ import annotations

import numpy as np
from scipy.optimize import lsq_linear

from .mujoco_ik import MujocoIKSolver


class QPIKSolver(MujocoIKSolver):
    # Effective nullspace posture gain. The stock dm_robotics solver drives the
    # redundant DOF toward the reference posture through the TRUE (undamped) task
    # nullspace; an offline identification against the stock oracle (see
    # tests/test_qp_ik.py) showed its per-step motion is
    #   dq_null ≈ effective_nullspace_gain · (I − J⁺J)(q_ref − q)
    # with this gain stable across configs (wrist-singular, ready). This posture
    # pull is exactly the anti-windup the one-shot labs solver lacks: it keeps
    # joint 7 near neutral instead of letting it wind to its limit (the spin).
    effective_nullspace_gain = 0.2548

    # Priority weight on the Cartesian task vs the nullspace posture bias. Large so
    # the posture term acts only in the task nullspace (strict-hierarchy approx).
    cartesian_priority_weight = 1.0e3

    # --- deep-elbow-fold hunting fix (see module docstring) ---
    # Joint index of the elbow (fr3_joint4); its LOWER limit (-3.0421 rad) is the
    # one hardware folds toward when the target is near the base.
    _fold_joint = 3
    # Onset distance (rad) for the EARLIER/steeper avoidance law on that joint's
    # lower-limit approach, replacing the standard `minimum_distance_from_joint_
    # position_limit` (0.3) x `joint_position_limit_velocity_scale` (0.95) linear
    # cap with `max_joint_delta * (distance / fold_onset_distance) ** fold_power`
    # for distance < fold_onset_distance. Identified by sweeping onset/power
    # against the wild-region stock oracle (tests/test_qp_ik.py) for the setting
    # that most reduces worst-case divergence while keeping every original-oracle
    # assertion passing (mean/p90/>0.05-count/worst-case all held or improved).
    fold_onset_distance = 0.35
    fold_power = 2.0
    # Only apply the earlier/steeper cap when the command is near saturation
    # (fraction of max_lin_delta / max_rot_delta): this is the corner implicated
    # on hardware (large corrective commands while folded near the base), and
    # gating on it leaves the well-tested sub-saturation "operative regime" (and
    # every other joint/config) byte-identical to the un-gated linear law.
    fold_saturation_gate = 0.9

    def _bounds(self, qpos, cartesian_delta=None):
        """Per-joint [lb, ub] on the step delta: velocity clamp ∩ position-limit
        scaling. Mirrors the stock ControlParams (enable_joint_position_limits,
        minimum_distance_from_joint_position_limit, joint_position_limit_velocity_scale),
        except for the elbow's lower-limit approach under a near-saturated command
        (see `fold_onset_distance` / `fold_power` / `fold_saturation_gate`)."""
        m = self.max_joint_delta
        lb = np.full(7, -m, dtype=float)
        ub = np.full(7, m, dtype=float)
        min_dist = self.minimum_distance_from_joint_position_limit
        scale = self.joint_position_limit_velocity_scale
        lower = self.joint_range[:, 0]
        upper = self.joint_range[:, 1]

        fold_gated = False
        if cartesian_delta is not None:
            cd = np.asarray(cartesian_delta, dtype=float)
            lin_frac = np.linalg.norm(cd[:3]) / self.max_lin_delta if self.max_lin_delta else 0.0
            rot_frac = np.linalg.norm(cd[3:6]) / self.max_rot_delta if self.max_rot_delta else 0.0
            fold_gated = max(lin_frac, rot_frac) >= self.fold_saturation_gate

        for i in range(7):
            du = upper[i] - qpos[i]
            dl = qpos[i] - lower[i]
            if i == self._fold_joint and fold_gated and dl < self.fold_onset_distance:
                lb[i] = max(lb[i], -max(0.0, m * (dl / self.fold_onset_distance) ** self.fold_power))
            elif dl < min_dist:
                lb[i] = max(lb[i], -max(0.0, scale * dl))
            if du < min_dist:
                ub[i] = min(ub[i], max(0.0, scale * du))
        return lb, ub

    def _solve_joint_delta(self, cartesian_delta, qpos):
        qpos = np.asarray(qpos, dtype=float)
        J = self._site_jacobian(qpos)                 # 6 x 7
        v = np.asarray(cartesian_delta, dtype=float)  # 6

        lb, ub = self._bounds(qpos, v)
        reg = np.sqrt(self.regularization_weight)
        I7 = np.eye(7)

        # Hierarchy 1 — Cartesian task: box-constrained damped least squares
        #   min ‖J dq - v‖² + reg‖dq‖²   s.t. lb <= dq <= ub
        # (the box couples joints near a limit, unlike the one-shot post-clip).
        A = np.vstack([J, reg * I7])
        b = np.concatenate([v, np.zeros(7)])
        dq_p = lsq_linear(A, b, bounds=(lb, ub), method="trf",
                          tol=1e-10, max_iter=200).x

        # Hierarchy 2 — posture bias in the TRUE task nullspace (anti-windup).
        # The desired posture velocity is CAPPED per-joint at the step limit before
        # projection (the stock nullspace QP's joint-velocity limit): otherwise a
        # joint far from the reference (e.g. joint 7 near its limit, error ~2.7 rad)
        # would inject a huge, un-stock-like coupled motion into the other joints.
        m = self.max_joint_delta
        q_ref = self.nullspace_joint_position_reference
        q_dot0 = np.clip(self.effective_nullspace_gain * (q_ref - qpos), -m, m)
        N = I7 - np.linalg.pinv(J) @ J
        dq_ns = N @ q_dot0

        return np.clip(dq_p + dq_ns, lb, ub)
