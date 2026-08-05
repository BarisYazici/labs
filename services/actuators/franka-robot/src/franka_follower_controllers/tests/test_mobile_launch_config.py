"""ROS-free contract tests for the mobile controller config + launch helpers."""
from pathlib import Path
import sys

import yaml

_PKG = Path(__file__).parents[1]
sys.path.insert(0, str(_PKG / "launch"))

CONFIG = _PKG / "config" / "mobile_follower_controllers.yaml"

EXPECTED_TYPES = {
    "joint_state_broadcaster": "joint_state_broadcaster/JointStateBroadcaster",
    "swerve_drive_controller": "franka_mobile/SwerveDriveController",
    "left_franka_robot_state_broadcaster": "franka_robot_state_broadcaster/FrankaRobotStateBroadcaster",
    "right_franka_robot_state_broadcaster": "franka_robot_state_broadcaster/FrankaRobotStateBroadcaster",
    "left_safe_gravity_compensation_controller": "franka_follower_controllers/SafeGravityCompensationController",
    "right_safe_gravity_compensation_controller": "franka_follower_controllers/SafeGravityCompensationController",
    "left_joint_follower_controller": "franka_follower_controllers/JointFollowerController",
    "right_joint_follower_controller": "franka_follower_controllers/JointFollowerController",
}


def _cfg():
    return yaml.safe_load(CONFIG.read_text())["/**"]


def test_controller_manager_runs_at_1khz_with_rt_priority():
    cm = _cfg()["controller_manager"]["ros__parameters"]
    assert cm["update_rate"] == 1000
    assert cm["thread_priority"] == 98
    assert cm["overruns"]["manage"] is False


def test_every_controller_name_maps_to_the_expected_plugin_type():
    cm = _cfg()["controller_manager"]["ros__parameters"]
    actual = {k: v["type"] for k, v in cm.items() if isinstance(v, dict) and "type" in v}
    assert actual == EXPECTED_TYPES


def test_arm_prefix_spellings_match_each_controller_contract():
    cfg = _cfg()
    for side in ("left", "right"):
        # labs controllers add the underscore themselves
        assert cfg[f"{side}_safe_gravity_compensation_controller"]["ros__parameters"]["arm_prefix"] == side
        assert cfg[f"{side}_joint_follower_controller"]["ros__parameters"]["arm_prefix"] == side
        assert cfg[f"{side}_joint_follower_controller"]["ros__parameters"]["arm_id"] == "fr3v2"
        assert cfg[f"{side}_safe_gravity_compensation_controller"]["ros__parameters"]["robot_type"] == "fr3v2"
        # upstream broadcaster expects the underscore baked in
        bc = cfg[f"{side}_franka_robot_state_broadcaster"]["ros__parameters"]
        assert bc["arm_prefix"] == f"{side}_"
        assert bc["robot_type"] == "fr3v2"


def test_static_config_omits_the_runtime_only_keys():
    cfg = _cfg()
    for side in ("left", "right"):
        params = cfg[f"{side}_joint_follower_controller"]["ros__parameters"]
        assert "target_joint_states_topic_name" not in params
        assert "sync_after_activation" not in params


def test_swerve_limits_are_conservative_and_symmetric():
    p = _cfg()["swerve_drive_controller"]["ros__parameters"]
    assert p["wheel_1_link_name"] == "argo_drive_front_link"
    assert p["wheel_2_link_name"] == "argo_drive_rear_link"
    for axis in ("x", "y"):
        lim = p["linear"][axis]
        assert lim["has_velocity_limits"] is True
        assert lim["max_velocity"] == 0.3
        assert lim["min_velocity"] == -0.3
        assert lim["has_acceleration_limits"] is True
        assert lim["max_acceleration"] == 0.5
        assert lim["min_acceleration"] == -0.5
        # spec section 5 asks for velocity AND accel AND jerk limits
        assert lim["has_jerk_limits"] is True
        assert lim["max_jerk"] == 2.0
        assert lim["min_jerk"] == -2.0
    ang = p["angular"]["z"]
    assert ang["max_velocity"] == 0.5
    assert ang["min_velocity"] == -0.5
    assert ang["max_acceleration"] == 0.5
    assert ang["min_acceleration"] == -0.5
    assert ang["has_jerk_limits"] is True
    assert ang["max_jerk"] == 2.0


def test_odometry_tf_and_nav_are_off_until_something_consumes_them():
    p = _cfg()["swerve_drive_controller"]["ros__parameters"]
    assert p["enable_odom_tf"] is False
    assert p["enable_odom_nav"] is False
