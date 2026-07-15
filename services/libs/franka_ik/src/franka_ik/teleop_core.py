"""Hardware-free teleop transforms for the franka-vr node.

Ports the DROID cartesian-velocity -> stock-mujoco-IK -> joint chain into a unit
that takes a VRPolicy 7-vec + measured robot state and returns the absolute joint
target (for the franka_ros2 follower), the joint-velocity action (recorded, to
match the DROID/openpi action space), and the Robotiq width percent.
"""
import numpy as np
# Imported at module load (not lazily inside pose_to_xyz_euler) so the first
# robot_state callback doesn't pay a multi-100ms scipy import on the executor
# thread — that stall would delay state ingestion and jitter the command stream.
from scipy.spatial.transform import Rotation


def normalize_euler(euler):
    """Wrap each angle into (-pi, pi]. Fixes the roll-wrap corruption the ACT
    analysis found in recorded cartesian_position."""
    e = np.asarray(euler, dtype=float)
    return (e + np.pi) % (2 * np.pi) - np.pi


def pose_to_xyz_euler(position, quat_xyzw):
    """Convert a pose (xyz position + quaternion [x,y,z,w]) to [x,y,z, roll,pitch,yaw].

    franka_ros2 v3.4.0 publishes FrankaRobotState.o_t_ee as geometry_msgs/PoseStamped
    (position + orientation quaternion), NOT the raw libfranka 16-float column-major
    O_T_EE matrix. Euler is XYZ extrinsic (matching droid's scipy 'xyz' convention),
    normalized to (-pi, pi].
    """
    pos = np.asarray(position, dtype=float)
    rpy = Rotation.from_quat(np.asarray(quat_xyzw, dtype=float)).as_euler("xyz")
    return np.concatenate([pos, normalize_euler(rpy)])


def xyz_euler_to_pos_quat(cart6):
    """Inverse of pose_to_xyz_euler: DROID cartesian_position [x,y,z,roll,pitch,yaw]
    (euler = scipy "xyz", extrinsic) -> (pos[3], quat_xyzw[4]) for PoseStamped."""
    c = np.asarray(cart6, dtype=float)
    return c[:3], Rotation.from_euler("xyz", c[3:]).as_quat()


class TeleopMapper:
    def __init__(self, ik, control_hz=15, gripper_invert=False):
        self._ik = ik
        self._control_hz = control_hz
        self._gripper_invert = gripper_invert

    def compute(self, action7, info, robot_state):
        action7 = np.asarray(action7, dtype=float)
        cart_vel6 = action7[:6]
        jv_norm = self._ik.cartesian_velocity_to_joint_velocity(cart_vel6, robot_state)
        joint_delta = self._ik.joint_velocity_to_delta(jv_norm)  # rad per step
        q_target = np.asarray(robot_state["joint_positions"], dtype=float) + joint_delta
        dq_action = joint_delta * self._control_hz  # rad/s -> DROID/openpi action
        g = float(np.clip(info.get("target_gripper_position", 0.0), 0.0, 1.0))
        gripper_width_pct = 1.0 - g if self._gripper_invert else g
        return {
            "q_target": q_target,
            "dq_action": dq_action,
            "gripper_width_pct": gripper_width_pct,
            # Commanded ABSOLUTE cartesian target, pre-IK (DROID-faithful action space).
            "target_cartesian": np.asarray(info["target_cartesian_position"], dtype=float),
        }
