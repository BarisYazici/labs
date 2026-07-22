import numpy as np
from scipy.spatial.transform import Rotation

from lerobot_conversion.droid_conventions import (
    CARTESIAN_POSITION_NAMES,
    pose_quat_to_cartesian_position,
    robotiq_knuckle_to_droid_gripper,
    width_pct_to_droid_gripper,
)


def test_cartesian_position_is_xyz_then_extrinsic_xyz_euler():
    q = Rotation.from_euler("xyz", [0.2, -0.5, 1.1]).as_quat()
    out = pose_quat_to_cartesian_position([0.4, -0.1, 0.3], q)
    assert np.allclose(out, [0.4, -0.1, 0.3, 0.2, -0.5, 1.1], atol=1e-9)
    assert CARTESIAN_POSITION_NAMES == ["x", "y", "z", "roll", "pitch", "yaw"]


def test_gripper_action_endpoints_map_to_droid_open0_closed1():
    assert width_pct_to_droid_gripper(1.0) == 0.0  # full width = OPEN -> 0
    assert width_pct_to_droid_gripper(0.0) == 1.0  # zero width = CLOSED -> 1


def test_gripper_state_endpoints_knuckle_rad_to_droid():
    assert robotiq_knuckle_to_droid_gripper(0.0) == 0.0   # knuckle 0.0 rad = OPEN
    assert robotiq_knuckle_to_droid_gripper(0.8) == 1.0   # 0.8 rad = CLOSED
    assert robotiq_knuckle_to_droid_gripper(0.8208) == 1.0  # observed overtravel clips
