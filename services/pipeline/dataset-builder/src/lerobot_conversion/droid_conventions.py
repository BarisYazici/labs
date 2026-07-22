"""DROID export conventions (ROS-free): pose/gripper representations for the exporter.

Locked conventions:
- `cartesian_position` is the DROID-faithful 6-vec [x, y, z (m), roll, pitch, yaw (rad)],
  euler via scipy `Rotation.as_euler("xyz")` (extrinsic xyz) -- matches
  `franka_ik.teleop_core.pose_to_xyz_euler`/`xyz_euler_to_pos_quat`.
- DROID `gripper_position` is 0.0 = fully OPEN -> 1.0 = fully CLOSED. Our ROS topics keep
  their own semantics (see `deployments/fr3_droid/config_vr.yml`):
    * `target_gripper_width_percent`: 1.0 = open width, 0.0 = closed width (action topic).
    * Robotiq 2F-85 `joint_states` knuckle position: 0.0 rad = open, 0.8 rad (max) = closed
      (state topic; applies to every station -- all rigs use the Robotiq 2F-85).
  The shared `robotiq_conventions` package maps those source semantics to the
  DROID 0=open/1=closed axis.
"""

import numpy as np
from robotiq_conventions import (
    ROBOTIQ_KNUCKLE_CLOSED_RAD,
    closed01_to_width_percent,
    knuckle_rad_to_closed01,
    width_percent_to_closed01,
)
from scipy.spatial.transform import Rotation

CARTESIAN_POSITION_NAMES = ["x", "y", "z", "roll", "pitch", "yaw"]
__all__ = [
    "CARTESIAN_POSITION_NAMES",
    "ROBOTIQ_KNUCKLE_CLOSED_RAD",
    "closed01_to_width_percent",
    "knuckle_rad_to_closed01",
    "pose_quat_to_cartesian_position",
    "robotiq_knuckle_to_droid_gripper",
    "width_pct_to_droid_gripper",
    "width_percent_to_closed01",
]


def pose_quat_to_cartesian_position(position_xyz, quat_xyzw) -> list[float]:
    """(pos[3], quat_xyzw[4]) -> DROID cartesian_position [x,y,z,roll,pitch,yaw] (len 6)."""
    pos = np.asarray(position_xyz, dtype=float)
    rpy = Rotation.from_quat(np.asarray(quat_xyzw, dtype=float)).as_euler("xyz")
    return np.concatenate([pos, rpy]).tolist()


width_pct_to_droid_gripper = width_percent_to_closed01
robotiq_knuckle_to_droid_gripper = knuckle_rad_to_closed01
