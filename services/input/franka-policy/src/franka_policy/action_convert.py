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

from robotiq_conventions import (
    closed01_to_width_percent,
    knuckle_rad_to_closed01,
)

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
    from .rot6d import rot6d_to_matrix
except ImportError:  # pragma: no cover - bare-file import in tests / dev runs
    from rot6d import rot6d_to_matrix


MEASURED_O_T_EE_TO_WRIST_TCP_SITE = np.array([
    [0.7071067757867114, 0.7071067865863839, -0.0000000277477995, -0.0000000044029498],
    [-0.7071067865863837, 0.7071067757867119, 0.0000000189153024, -0.0000000007944583],
    [0.0000000329957958, 0.0000000062455188, 1.0000000000000000, -0.0705999854597445],
    [0.0000000000000000, 0.0000000000000000, 0.0000000000000000, 1.0000000000000000]
], dtype=np.float64)
MEASURED_O_T_EE_TO_WRIST_TCP_SITE.setflags(write=False)


def adapt_action_to_wrist_target(contract, action):
    """Decode one model action into an absolute wrist_tcp_site target.

    Both production contracts emit ``[xyz, rot6d, closed01]``. The station
    contract's pose is expressed at measured ``O_T_EE`` and is rigidly adapted
    to the wrist TCP; the DROID contract is already in the wrist-TCP frame.
    """
    action = np.asarray(action, dtype=float)
    if action.shape != (10,):
        raise ValueError(f"action must have shape (10,), got {action.shape}")
    if not np.all(np.isfinite(action)):
        raise ValueError("action must contain only finite values")
    if contract.action_rotation != "rot6d":
        raise ValueError("action rotation must be rot6d")
    if contract.action_gripper_axis != "closed01":
        raise ValueError("action gripper axis must be closed01")

    rot6d = action[3:9]
    first_axis = rot6d[:3]
    second_axis = rot6d[3:]
    first_norm = np.linalg.norm(first_axis)
    if first_norm <= 1e-12:
        raise ValueError("action contains a degenerate rot6d rotation")
    first_unit = first_axis / first_norm
    second_orthogonal = second_axis - np.dot(first_unit, second_axis) * first_unit
    if np.linalg.norm(second_orthogonal) <= 1e-12:
        raise ValueError("action contains a degenerate rot6d rotation")

    model_target = np.eye(4, dtype=np.float64)
    model_target[:3, :3] = rot6d_to_matrix(rot6d)
    model_target[:3, 3] = action[:3]
    model_target[2, 3] += float(contract.ee_z_offset_m)
    if not np.all(np.isfinite(model_target)):
        raise ValueError("action decoded to a non-finite transform")
    if contract.action_pose_frame == "measured_o_t_ee":
        wrist_target = model_target @ MEASURED_O_T_EE_TO_WRIST_TCP_SITE
    elif contract.action_pose_frame == "fk_policy_site":
        wrist_target = model_target
    else:
        raise ValueError(f"unsupported action pose frame: {contract.action_pose_frame!r}")
    return wrist_target, float(np.clip(action[9], 0.0, 1.0))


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


def action_to_q_target(
    wrist_target,
    gripper_closed01,
    measured_knuckle_rad,
    robot_state,
    ik,
    mapper,
    gripper_max_delta=None,
    gripper_invert=True,
):
    """Convert a pre-adapted wrist-TCP target into a bounded joint target.

    ``measured_knuckle_rad`` remains raw until immediately before gripper rate
    limiting. Hardware width-percent conversion is performed only on the egress
    value; arm realization still uses the unchanged TeleopMapper clamp path.
    """
    target = np.asarray(wrist_target, dtype=float)
    if target.shape != (4, 4):
        raise ValueError(f"wrist target must have shape (4, 4), got {target.shape}")
    if not np.all(np.isfinite(target)):
        raise ValueError("wrist target must contain only finite values")
    pose6 = np.concatenate([
        target[:3, 3],
        Rotation.from_matrix(target[:3, :3]).as_euler("xyz"),
    ])
    pose_err = compute_pose_err(robot_state["cartesian_position"], pose6)
    cart_vel6 = ik.cartesian_delta_to_velocity(pose_err)

    grip_cmd = float(np.clip(gripper_closed01, 0.0, 1.0))
    if gripper_max_delta is not None:
        measured_closed01 = knuckle_rad_to_closed01(measured_knuckle_rad)
        grip_cmd = rate_limit_gripper(
            grip_cmd, measured_closed01, gripper_max_delta
        )
    teleop_action7 = np.concatenate([cart_vel6, [grip_cmd]])
    info = {
        "target_gripper_position": grip_cmd,
        "target_cartesian_position": pose6,
    }
    result = mapper.compute(teleop_action7, info, robot_state)
    result["gripper_closed01"] = grip_cmd
    result["gripper_width_pct"] = (
        closed01_to_width_percent(grip_cmd)
        if gripper_invert
        else float(np.clip(grip_cmd, 0.0, 1.0))
    )
    return result
