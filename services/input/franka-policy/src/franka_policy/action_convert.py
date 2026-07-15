"""Cartesian ACT action -> bounded joint target, reusing franka-vr's IK verbatim.

An ACT action is an ABSOLUTE Cartesian EE pose + gripper.  We turn it into the
same kind of per-step-clamped ``q_target`` the VR teleop path produces, by
feeding the pose error through the SAME ``MujocoIKSolver`` + ``TeleopMapper`` the
Quest uses (design §5.5).  No new IK and no new clamping: the round trip
``cartesian_delta_to_velocity`` -> (inside ``TeleopMapper.compute``)
``cartesian_velocity_to_delta`` re-applies the stock per-step caps
(max_lin_delta=0.075 m, max_rot_delta=0.15 rad), so even a far target ramps in
safely instead of jumping.

``normalize_euler`` is imported from ``franka_ik`` (single source of truth —
do not fork the math); a path fallback makes the import work in tests /
ad-hoc runs where the franka_ik package isn't already installed on PYTHONPATH.
"""
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation

try:
    from franka_ik import normalize_euler
except ImportError:  # pragma: no cover - path glue for tests / dev runs
    _FRANKA_IK_SRC = os.path.normpath(os.path.join(
        os.path.dirname(os.path.realpath(__file__)),
        "..", "..", "..", "..", "libs", "franka_ik", "src"))
    if _FRANKA_IK_SRC not in sys.path:
        sys.path.insert(0, _FRANKA_IK_SRC)
    from franka_ik import normalize_euler

# rot6d action decode (train/serve mirror of droid action_to_pose7(rot6d=True)).
# Relative-then-absolute import so this works as a colcon package and as a bare
# file on sys.path in the tests.
try:
    from .rot6d import rot6d_to_euler_xyz, rot6d_to_matrix
except ImportError:  # pragma: no cover - bare-file import in tests / dev runs
    from rot6d import rot6d_to_euler_xyz, rot6d_to_matrix

def action_to_pose7(action, action_space="euler", ee_z_offset=0.0):
    """Policy action (7 or 10) -> canonical pose7 [x,y,z, r,p,y, grip].

    action_space="euler": action is already [xyz, rpy, grip] (7,) -> returned as-is.
    action_space="rot6d": action is [xyz(3), rot6d(6), grip(1)] (10,) -> the 6D
    rotation is decoded to XYZ-euler (droid action_to_pose7(rot6d=True) mirror) and
    the gripper (action[-1]) is appended. Either way the rest of the pipeline sees
    the SAME [xyz, euler, grip] target, so the IK path is identical for both.

    ee_z_offset: world-Z SCENE CALIBRATION added to the commanded target position
    (meters); positive raises the commanded pose (PolicyConfig.ee_z_offset).
    Distinct from the frame-level TCP fix (POLICY_EE_SITE) -- this compensates
    for the physical table height differing from the training scene. Default 0.0
    is a no-op (back-compat with callers that don't pass it).
    """
    a = np.asarray(action, dtype=float).reshape(-1)
    if action_space == "rot6d":
        euler = rot6d_to_euler_xyz(a[3:9])
        pose7 = np.concatenate([a[:3], euler, a[9:10]])
    else:
        pose7 = a[:7].copy()
    pose7[2] += ee_z_offset
    return pose7


def rate_limit_gripper(target, measured, max_delta):
    """Rate-limit a gripper command: clamp `target` to ±`max_delta` of `measured`.

    DROID does not command the absolute gripper target each tick — it RATES the
    gripper at ``max_gripper_delta`` per step (polymetis velocity-limited gripper).
    We reproduce that by capping the per-tick change in the commanded gripper
    position to ±max_delta relative to the MEASURED gripper position
    (``robot_state["gripper_position"]``). So a full open<->close (Δ=1.0) ramps over
    ``ceil(1/max_delta)`` ticks (4 at the 0.25 default) instead of jumping.

    All values are in the policy convention (0=open..1=closed), i.e. BEFORE
    gripper_invert — the invert is applied downstream so this is invert-agnostic.
    Pure (no ROS/mujoco) so it unit-tests standalone.
    """
    target = float(target)
    measured = float(measured)
    md = abs(float(max_delta))
    return float(np.clip(target, measured - md, measured + md))


def select_hold_target(policy_running, last_cmd_q, measured_q):
    """Choose the joint target to republish on a HOLD tick (no live action this
    tick, either a buffer underrun mid-episode or the policy is disengaged).

    DROID/polymetis semantics: BETWEEN live commands the controller keeps
    converging toward the LAST COMMANDED target, not the measured position.
    Commanding freshly-sampled measured q on every underrun yanks the setpoint
    back to the (possibly lagging) arm position and stutters. So:

    policy_running: True iff the policy is currently engaged (node's `_enabled`)
        for this tick.
    last_cmd_q: the last live-published joint target since the CURRENT policy
        start (list/array), or None if none has been published yet this episode
        (fresh start) or the policy isn't running (must be reset on every start
        so a stale target from a previous episode can never be replayed).
    measured_q: the currently measured joint position (list/array) -- always the
        safe fallback.

    Mid-episode underrun (policy_running and a live target already exists this
    episode): hold last_cmd_q. Otherwise (pre-first-action or stopped): hold
    measured_q -- unchanged legacy HOLD behavior.

    Pure (no ROS/mujoco) so it unit-tests standalone.
    """
    if policy_running and last_cmd_q is not None:
        return last_cmd_q
    return measured_q


def euler_to_quat_xyzw(euler):
    """Extrinsic-xyz Euler [roll, pitch, yaw] -> quaternion [x, y, z, w].

    Uses scipy ``Rotation.from_euler('xyz', ...)`` — the SAME convention the state
    is built with (``pose_to_xyz_euler`` -> ``as_euler('xyz')``) and the rot6d
    decode targets (``rot6d.matrix_to_euler_xyz`` ~= scipy 'xyz'), so the quaternion
    published to the cartesian controller is in one consistent frame with training.
    scipy's ``as_quat()`` returns [x, y, z, w] (scalar-last) — the geometry_msgs
    Quaternion field order. Pure (scipy only, no ROS) for round-trip unit testing.
    """
    from scipy.spatial.transform import Rotation  # lazy: keep import light for tests

    euler = np.asarray(euler, dtype=float).reshape(3)
    return Rotation.from_euler("xyz", euler).as_quat()  # [x, y, z, w]


def matrix_to_quat_xyzw(R):
    """(3,3) rotation matrix -> quaternion [x, y, z, w] (scipy, scalar-last).

    scipy's ``as_quat()`` returns [x, y, z, w] — the geometry_msgs Quaternion
    field order. Pure (scipy only, no ROS) for round-trip unit testing.
    """
    from scipy.spatial.transform import Rotation  # lazy: keep import light for tests

    return Rotation.from_matrix(np.asarray(R, dtype=float).reshape(3, 3)).as_quat()


def action_to_pos_quat(action, action_space="euler", ee_z_offset=0.0):
    """Policy action (7 or 10) -> (xyz(3), quat_xyzw(4), gripper) for the
    Cartesian-pose path — rotation decoded DIRECTLY to a quaternion, never via euler.

    This is the singularity-safe sibling of ``action_to_pose7``. For a rot6d
    checkpoint the rotation is recovered as an orthonormal matrix (Gram-Schmidt,
    ``rot6d_to_matrix``) and converted straight to a quaternion. The euler decoder
    (rot6d -> XYZ-euler) used by the joint/IK path reintroduces the very gimbal-lock
    / ±pi-wrap pathologies rot6d exists to avoid: near pitch ~= ±90 deg the euler
    triple is ill-conditioned and a quaternion rebuilt from it tilts/flips for no
    physical reason. The cartesian_impedance_controller consumes a quaternion, so we
    keep the whole rotation in SO(3) (matrix/quat) end-to-end and skip euler.

    action_space="euler": legacy 7-dim [xyz, rpy, grip]; the euler is converted to a
    quaternion (scipy 'xyz') — still no wrap math, the euler IS the representation.
    action_space="rot6d": 10-dim [xyz(3), rot6d(6), grip(1)]; rot6d -> matrix -> quat.

    ee_z_offset: world-Z scene calibration (meters, see ``action_to_pose7``)
    added to the commanded xyz[2] -- this path doesn't route through
    ``action_to_pose7`` (rotation stays quaternion-only), so the offset is
    applied here directly to keep the two output modes in parity. Default 0.0
    is a no-op.
    """
    a = np.asarray(action, dtype=float).reshape(-1)
    xyz = a[:3].copy()
    xyz[2] += ee_z_offset
    if action_space == "rot6d":
        quat = matrix_to_quat_xyzw(rot6d_to_matrix(a[3:9]))
        return xyz, np.asarray(quat, dtype=float), float(a[9])
    quat = euler_to_quat_xyzw(a[3:6])
    return xyz, np.asarray(quat, dtype=float), float(a[6])


def compute_pose_err(cartesian_position, action7):
    """Pose error (6,) with DROID ``pose_diff(target, source)`` semantics.

    Translation is target-current. Rotation is the true relative SO(3) rotation
    ``R_target * R_current.inv()`` expressed back as XYZ Euler, matching
    ``droid.misc.transformations.angle_diff``. Component-wise Euler subtraction
    is only correct for same-axis rotations and creates fixed orientation biases
    for general wrist poses.
    """
    cur = np.asarray(cartesian_position, dtype=float).reshape(6)   # [xyz, rpy]
    tgt = np.asarray(action7, dtype=float).reshape(-1)[:6]
    pose_err = np.empty(6)
    pose_err[:3] = tgt[:3] - cur[:3]
    pose_err[3:] = (
        Rotation.from_euler("xyz", tgt[3:6])
        * Rotation.from_euler("xyz", cur[3:6]).inv()
    ).as_euler("xyz")
    return pose_err


def action_to_q_target(action, robot_state, ik, mapper, action_space="euler",
                       gripper_max_delta=None, ee_z_offset=0.0):
    """Absolute Cartesian action -> {q_target, dq_action, gripper_width_pct}.

    action: the policy action — (7,) [x,y,z, r,p,y, grip] when action_space="euler"
        (the legacy default), or (10,) [xyz(3), rot6d(6), grip(1)] when
        action_space="rot6d" (act_wrench_dagger_ft4). Both are ABSOLUTE Cartesian
        targets; the 6D rotation is decoded to euler first (action_to_pose7) so the
        downstream IK path is byte-identical for both layouts. grip is action[-1].
    robot_state: the dict franka-vr builds:
        {"cartesian_position": (6,), "joint_positions": (7,),
         "joint_velocities": (7,), "gripper_position": float}.
    ik:     a franka_ik.MujocoIKSolver.
    mapper: a franka_ik.TeleopMapper wrapping that ik.

    Identical path to the VR teleop (§5.5): pose_err -> normalized cartesian
    velocity -> TeleopMapper.compute (which re-clamps per step). The gripper
    target rides through ``info["target_gripper_position"]`` exactly as VR, so
    ``gripper_invert`` is honored by the mapper.

    gripper_max_delta: when not None, the gripper target is RATE-LIMITED to
        ±gripper_max_delta of the measured gripper position (DROID parity, A2)
        BEFORE it is handed to the mapper — so the mapper's clip([0,1]) + invert
        still apply unchanged on top of the rated target. None (default) keeps the
        legacy absolute/unrated pass-through (used by the existing IK unit tests).
    ee_z_offset: world-Z scene calibration (meters, see ``action_to_pose7``);
        threaded straight through to the pose7 decode. Default 0.0 is a no-op.
    """
    pose7 = action_to_pose7(action, action_space, ee_z_offset)     # [xyz, euler, grip]
    pose_err = compute_pose_err(robot_state["cartesian_position"], pose7)
    cart_vel6 = ik.cartesian_delta_to_velocity(pose_err)           # normalized vel
    grip_cmd = pose7[6]
    if gripper_max_delta is not None:
        grip_cmd = rate_limit_gripper(grip_cmd, robot_state["gripper_position"],
                                      gripper_max_delta)
    teleop_action7 = np.concatenate([cart_vel6, [grip_cmd]])
    info = {"target_gripper_position": float(grip_cmd)}
    return mapper.compute(teleop_action7, info, robot_state)        # SAME path as VR
