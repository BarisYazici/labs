"""Modern-mujoco inverse kinematics — py3.12-safe drop-in for the stock DROID IK.

This module replaces the legacy DROID "stock" IK
(``droid.robot_ik.robot_ik_solver_stock.RobotIKSolver``) which is built on
``dm_robotics`` / ``dm-control 1.0.9`` / ``mujoco 2.3.1`` — a 2022-era stack that
will not install on ROS 2 Jazzy's Python 3.12.  ``MujocoIKSolver`` implements the
SAME public interface (same method names, same units/semantics) so it is a
drop-in for ``franka_ik.teleop_core.TeleopMapper``, but it uses the current
``mujoco`` Python package directly: no ``dm_control``, no ``dm_robotics``.

What TeleopMapper needs (and this class provides), all expressed the same way the
stock solver expressed them:

  * ``cartesian_velocity_to_joint_velocity(cart_vel6, robot_state) -> ndarray[7]``
    Returns a NORMALIZED joint velocity (joint_delta / max_joint_delta).
  * ``joint_velocity_to_delta(jv) -> ndarray[7]``   (rad per control step)
  * ``gripper_velocity_to_delta(gv) -> float``
  * attribute ``control_hz`` (int)

Round-tripping ``joint_velocity_to_delta(cartesian_velocity_to_joint_velocity(v, rs))``
yields the per-step joint delta (rad), exactly as the stock solver did, because
the per-joint delta is clamped to ``+/- max_joint_delta`` before normalization.

Pipeline (mirrors robot_ik_solver_stock.py):
  1. ``cartesian_velocity_to_delta``: normalized [-1,1] cartesian velocity ->
     per-step cartesian delta.  lin/rot split, each unit-normalized if its norm
     exceeds 1, then scaled by ``max_lin_delta`` / ``max_rot_delta``.
  2. Damped-least-squares site Jacobian solve for the per-step joint delta:
         dq = Jt (J Jt + lambda^2 I)^-1 v
     plus a nullspace bias toward the reference posture [0]*7:
         dq += (I - J^+ J) k_ns (q_ref - q)
     then a joint-limit velocity scale near the limits, then a per-joint clamp
     of |dq_i| <= max_joint_delta.
  3. ``joint_velocity = joint_delta / max_joint_delta`` (the normalized return).

The DLS damping ``lambda^2`` is the stock ``regularization_weight`` (1e-2): the
stock dm_robotics QP minimizes ``||J dq - v||^2 + reg ||dq||^2`` whose solution is
``dq = (J^T J + reg I)^-1 J^T v = J^T (J J^T + reg I)^-1 v``.

MJCF asset
----------
Loads the vendored FR3 model directly with ``mujoco.MjModel.from_xml_path`` from
``assets/franka/fr3.xml`` (shipped as package data; the same kinematics the stock
solver used; ``robot_type == "fr3"``).  The MJCF is kinematics-only: the meshes,
textures and visual geoms of the stock asset are stripped, since FK and the site
Jacobian depend on the kinematic tree alone (verified bit-identical).  The
controlled frame is the ``wrist_site`` site on ``fr3_hand`` — the exact site the
stock solver's ``cartesian_6d_velocity_effector`` used (see arm.py
``wrist_site``).  The 7 actuated joints are ``fr3_joint1..fr3_joint7``.

Idle-drift note (faithful to stock): ``nullspace_gain`` biases the arm toward
[0]*7 even on a zero cartesian command, so a held-still arm sees slow creep.  The
teleop entrypoints gate motion on the grip, so it does not surface in practice.
"""
import os

import numpy as np
import mujoco

from importlib import resources


def _resolve_model_path():
    """fr3.xml ships inside the franka_ik package (assets/franka/)."""
    return str(resources.files("franka_ik") / "assets" / "franka" / "fr3.xml")


_JOINT_NAMES = tuple("fr3_joint{}".format(i) for i in range(1, 8))
_WRIST_SITE = "wrist_site"


class MujocoIKSolver:
    """Damped-least-squares cartesian->joint IK on the modern mujoco package.

    Drop-in replacement for ``robot_ik_solver_stock.RobotIKSolver``.  The
    ``robot_model`` argument is accepted and ignored for constructor parity with
    the stock / pinocchio solvers.
    """

    def __init__(self, robot_model=None, model_path=None, site_name=None):
        del robot_model  # accepted for signature parity; the mujoco path ignores it.
        # Controlled site (FK + Jacobian). Defaults to the stock DROID
        # ``wrist_site`` (flange frame) so every existing caller -- VR teleop
        # included -- is byte-identical. Callers that need a different
        # controlled frame (e.g. the policy's ``wrist_tcp_site`` / polymetis
        # panda_hand_tcp parity) pass ``site_name`` explicitly.
        self.site_name = site_name or _WRIST_SITE

        # ---- stock constants (must match robot_ik_solver_stock.py) ----
        self.relative_max_joint_delta = np.array([0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2])
        self.max_joint_delta = self.relative_max_joint_delta.max()  # 0.2
        self.max_gripper_delta = 0.25
        self.max_lin_delta = 0.075
        self.max_rot_delta = 0.15
        self.control_hz = 15

        # DLS / nullspace / joint-limit params (stock ControlParams).
        self.regularization_weight = 1e-2          # lambda^2 in the DLS solve
        self.nullspace_gain = 0.025
        #  Stock DROID's reference posture, and deliberately kept even though two of
        #  its components are OUTSIDE the FR3's joint ranges: j4 is [-3.0421, -0.1518]
        #  and j6 is [0.5445, 4.5169], so a zero reference is 0.15 and 0.54 rad out of
        #  range respectively. It came from a Panda, whose j6 range ([-0.0175, 3.7525])
        #  does include zero.
        #
        #  That reads like a bug and is not one, because the reference is never tracked
        #  componentwise: a 6-D task on a 7-DOF arm leaves a nullspace of dimension
        #  exactly 1 (measured: trace(I - J+J) = 1.000 at both the ready pose and a
        #  near-wrist-singular config), so only the projection of (q_ref - q) onto that
        #  single redundant direction survives, and an out-of-range component produces
        #  no pull toward that limit. Measured: clamping the reference into range moves
        #  the settled posture at the ready pose by <= 0.003 rad, and over 40 random
        #  starts the share that settle inside the 0.3 rad limit-avoidance band is
        #  identical either way (19/40 both). Elsewhere in the workspace the two
        #  references do give materially different postures (up to 0.8 rad), with no
        #  evidence that either is better -- so this stays at the stock value that
        #  QPIKSolver.effective_nullspace_gain was identified against. Retune it only
        #  against a real task on hardware, never by making it "look feasible".
        self.nullspace_joint_position_reference = np.zeros(7)
        self.minimum_distance_from_joint_position_limit = 0.3
        self.joint_position_limit_velocity_scale = 0.95

        # ---- load the modern-mujoco model ----
        self._model_path = model_path or _resolve_model_path()
        self.model = mujoco.MjModel.from_xml_path(self._model_path)
        self.data = mujoco.MjData(self.model)

        # Resolve the controlled site + the 7 actuated joints, and their
        # qpos/dof addresses so the Jacobian columns and qpos writes are
        # explicit (robust even if the model gained extra dofs).
        self.site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, self.site_name)
        if self.site_id < 0:
            raise RuntimeError("site %r not found in %s" % (self.site_name, self._model_path))

        self.joint_ids = np.array(
            [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in _JOINT_NAMES]
        )
        if np.any(self.joint_ids < 0):
            raise RuntimeError("not all of %s found in %s" % (_JOINT_NAMES, self._model_path))
        self.qpos_adr = np.array([self.model.jnt_qposadr[j] for j in self.joint_ids])
        self.dof_adr = np.array([self.model.jnt_dofadr[j] for j in self.joint_ids])
        # Per-joint [lower, upper] limits straight from the MJCF.
        self.joint_range = np.array([self.model.jnt_range[j] for j in self.joint_ids])

    ### Inverse Kinematics ###
    def cartesian_velocity_to_joint_velocity(self, cartesian_velocity, robot_state):
        """Normalized cartesian velocity (+ robot state) -> normalized joint velocity."""
        cartesian_delta = self.cartesian_velocity_to_delta(cartesian_velocity)  # length 6, per step
        qpos = np.array(robot_state["joint_positions"], dtype=float)

        joint_delta = self._solve_joint_delta(cartesian_delta, qpos)
        return self.joint_delta_to_velocity(joint_delta)

    def forward_kinematics(self, qpos):
        """Wrist_site EE pose for the given joints -> (pos(3), euler_xyz(3)).

        The state the policy conditions on MUST be built in THIS frame (the frame the
        IK solves in), not the measured O_T_EE: they differ by the F_T_EE (measured
        45 deg + 0.174 m on this rig), and feeding O_T_EE spins the wrist + blocks the
        descent. DROID is immune because it also builds cartesian from FK(q). euler is
        extrinsic-xyz (scipy 'xyz'), the training/decode convention."""
        from scipy.spatial.transform import Rotation
        q = np.asarray(qpos, dtype=float).reshape(-1)[:7]
        self.data.qpos[self.qpos_adr] = q
        mujoco.mj_kinematics(self.model, self.data)
        pos = np.asarray(self.data.site_xpos[self.site_id], dtype=float).copy()
        xmat = np.asarray(self.data.site_xmat[self.site_id], dtype=float).reshape(3, 3)
        euler = Rotation.from_matrix(xmat).as_euler("xyz")
        return pos, euler

    def _site_jacobian(self, qpos):
        """6x7 world-frame site Jacobian [jacp; jacr] at the wrist site for qpos."""
        self.data.qpos[self.qpos_adr] = qpos
        mujoco.mj_forward(self.model, self.data)
        jacp = np.zeros((3, self.model.nv))
        jacr = np.zeros((3, self.model.nv))
        mujoco.mj_jacSite(self.model, self.data, jacp, jacr, self.site_id)
        full = np.vstack([jacp, jacr])           # 6 x nv
        return full[:, self.dof_adr]             # 6 x 7

    def _solve_joint_delta(self, cartesian_delta, qpos):
        """DLS + nullspace + joint-limit scale + clamp -> per-step joint delta (rad)."""
        J = self._site_jacobian(qpos)            # 6 x 7
        v = np.asarray(cartesian_delta, dtype=float)

        lam2 = self.regularization_weight
        JJt = J @ J.T                            # 6 x 6
        A = JJt + lam2 * np.eye(6)
        A_inv = np.linalg.inv(A)

        # Primary task: dq = J^T (J J^T + lam^2 I)^-1 v
        dq = J.T @ (A_inv @ v)

        # Nullspace bias toward the reference posture: (I - J^+ J) k_ns (q_ref - q)
        J_pinv = J.T @ A_inv                     # 7 x 6 damped pseudoinverse
        nullspace_proj = np.eye(7) - J_pinv @ J  # 7 x 7
        secondary = self.nullspace_gain * (self.nullspace_joint_position_reference - qpos)
        dq = dq + nullspace_proj @ secondary

        # Joint-limit avoidance: cap motion that drives a joint toward a nearby
        # limit.  Within `min_distance` of a limit, the per-step delta toward it
        # is capped at velocity_scale * remaining_distance (so it never crosses).
        dq = self._apply_joint_limits(dq, qpos)

        # Per-joint clamp |dq_i| <= max_joint_delta.
        dq = np.clip(dq, -self.max_joint_delta, self.max_joint_delta)
        return dq

    def _apply_joint_limits(self, dq, qpos):
        dq = dq.copy()
        min_dist = self.minimum_distance_from_joint_position_limit
        scale = self.joint_position_limit_velocity_scale
        lower = self.joint_range[:, 0]
        upper = self.joint_range[:, 1]
        for i in range(7):
            dist_upper = upper[i] - qpos[i]
            dist_lower = qpos[i] - lower[i]
            if dq[i] > 0 and dist_upper < min_dist:
                dq[i] = min(dq[i], max(0.0, scale * dist_upper))
            elif dq[i] < 0 and dist_lower < min_dist:
                dq[i] = max(dq[i], -max(0.0, scale * dist_lower))
        return dq

    ### Velocity To Delta ###
    def gripper_velocity_to_delta(self, gripper_velocity):
        gripper_vel_norm = np.linalg.norm(gripper_velocity)
        if gripper_vel_norm > 1:
            gripper_velocity = gripper_velocity / gripper_vel_norm
        return gripper_velocity * self.max_gripper_delta

    def cartesian_velocity_to_delta(self, cartesian_velocity):
        if isinstance(cartesian_velocity, list):
            cartesian_velocity = np.array(cartesian_velocity)

        lin_vel, rot_vel = cartesian_velocity[:3], cartesian_velocity[3:6]

        lin_vel_norm = np.linalg.norm(lin_vel)
        rot_vel_norm = np.linalg.norm(rot_vel)

        if lin_vel_norm > 1:
            lin_vel = lin_vel / lin_vel_norm
        if rot_vel_norm > 1:
            rot_vel = rot_vel / rot_vel_norm

        lin_delta = lin_vel * self.max_lin_delta
        rot_delta = rot_vel * self.max_rot_delta
        return np.concatenate([lin_delta, rot_delta])

    def joint_velocity_to_delta(self, joint_velocity):
        if isinstance(joint_velocity, list):
            joint_velocity = np.array(joint_velocity)

        relative_max_joint_vel = self.joint_delta_to_velocity(self.relative_max_joint_delta)
        max_joint_vel_norm = (np.abs(joint_velocity) / relative_max_joint_vel).max()

        if max_joint_vel_norm > 1:
            joint_velocity = joint_velocity / max_joint_vel_norm

        return joint_velocity * self.max_joint_delta

    ### Delta To Velocity ###
    def gripper_delta_to_velocity(self, gripper_delta):
        return gripper_delta / self.max_gripper_delta

    def cartesian_delta_to_velocity(self, cartesian_delta):
        if isinstance(cartesian_delta, list):
            cartesian_delta = np.array(cartesian_delta)

        cartesian_velocity = np.zeros_like(cartesian_delta, dtype=float)
        cartesian_velocity[:3] = cartesian_delta[:3] / self.max_lin_delta
        cartesian_velocity[3:6] = cartesian_delta[3:6] / self.max_rot_delta
        return cartesian_velocity

    def joint_delta_to_velocity(self, joint_delta):
        if isinstance(joint_delta, list):
            joint_delta = np.array(joint_delta)
        return joint_delta / self.max_joint_delta
