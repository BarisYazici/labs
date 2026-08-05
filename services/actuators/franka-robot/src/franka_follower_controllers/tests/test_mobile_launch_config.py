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
        # franka_robot_state_broadcaster.cpp:118 always appends its own "_"
        # separator (full_prefix = arm_prefix + "_"), so arm_prefix must NOT
        # carry a trailing underscore here either -- a prior version of this
        # config set arm_prefix to f"{side}_", which doubled up to
        # "left__fr3v2/robot_state" and made the broadcaster fail to activate
        # against the hardware's real "left_fr3v2/robot_state" interface
        # (Task 13 runtime finding).
        bc = cfg[f"{side}_franka_robot_state_broadcaster"]["ros__parameters"]
        assert bc["arm_prefix"] == side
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


def test_odom_tf_stays_off_but_the_diagnostic_message_is_on():
    p = _cfg()["swerve_drive_controller"]["ros__parameters"]
    assert p["enable_odom_tf"] is False
    # enable_odom_nav is a misleadingly named flag: despite the "nav" in the
    # name it gates whether the /swerve_drive_controller/odom nav_msgs/Odometry
    # message is ever published at all (not just TF/navigation consumers) --
    # false left the diagnostic topic silently dead (Task 11 Step 9 finding).
    assert p["enable_odom_nav"] is True


import pytest

import importlib.util

_spec = importlib.util.spec_from_file_location(
    "mobile_follower", _PKG / "launch" / "mobile_follower.launch.py"
)
mf = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(mf)


def _sample_config(arms_enabled: bool = True):
    arm = {
        "arm_id": "fr3v2",
        "robot_ip": "172.16.16.11",
        "upper_torque_thresholds_acceleration": [40.0] * 7,
        "upper_torque_thresholds_nominal": [40.0] * 7,
        "upper_force_thresholds_acceleration": [40.0] * 6,
        "upper_force_thresholds_nominal": [40.0] * 6,
        "target_topic_name": "/left/follower/vr/joint_states",
        "sync_after_activation": True,
        "active_controller_names": ["franka_robot_state_broadcaster"] if arms_enabled else [],
        "controller_names": (
            ["safe_gravity_compensation_controller", "joint_follower_controller"]
            if arms_enabled
            else []
        ),
    }
    right = dict(arm, robot_ip="172.16.16.12",
                 target_topic_name="/right/follower/vr/joint_states")
    return {
        "BASE": {"robot_ip": "172.16.16.10", "mock_hardware": False, "hw_thread_priority": 50},
        "LEFT": arm,
        "RIGHT": right,
    }


def test_xacro_mappings_are_python_list_literal_strings():
    m = mf.build_xacro_mappings(_sample_config())
    assert m["robot_types"] == "['tmrv0_2', 'fr3v2', 'fr3v2']"
    assert m["robot_ips"] == "['172.16.16.10', '172.16.16.11', '172.16.16.12']"
    assert m["robot_prefixes"] == "['', 'left', 'right']"
    assert m["hand"] == "false"          # Robotiq, not a Franka Hand
    assert m["is_async"] == "true"
    assert m["thread_priority"] == "50"
    assert m["use_fake_hardware"] == "false"
    assert m["fake_sensor_commands"] == "false"


def test_xacro_mappings_reject_a_missing_section():
    cfg = _sample_config()
    del cfg["RIGHT"]
    with pytest.raises(KeyError, match="RIGHT"):
        mf.build_xacro_mappings(cfg)


def test_spawn_plan_base_only():
    plan = mf.build_spawn_plan(_sample_config(arms_enabled=False))
    assert plan == [
        mf.SpawnEntry("joint_state_broadcaster", True),
        mf.SpawnEntry("swerve_drive_controller", True),
    ]


def test_spawn_plan_full_stack_prefixes_names_and_marks_activity():
    plan = mf.build_spawn_plan(_sample_config())
    assert plan == [
        mf.SpawnEntry("joint_state_broadcaster", True),
        mf.SpawnEntry("swerve_drive_controller", True),
        mf.SpawnEntry("left_franka_robot_state_broadcaster", True),
        mf.SpawnEntry("right_franka_robot_state_broadcaster", True),
        mf.SpawnEntry("left_safe_gravity_compensation_controller", False),
        mf.SpawnEntry("left_joint_follower_controller", False),
        mf.SpawnEntry("right_safe_gravity_compensation_controller", False),
        mf.SpawnEntry("right_joint_follower_controller", False),
    ]


def test_spawn_plan_rejects_an_unknown_controller_name():
    cfg = _sample_config()
    cfg["LEFT"]["controller_names"] = ["totally_made_up_controller"]
    with pytest.raises(ValueError, match="totally_made_up_controller"):
        mf.build_spawn_plan(cfg)


def test_runtime_parameter_block_carries_only_deployment_owned_keys():
    block = mf.build_runtime_parameter_block(_sample_config())["/**"]
    assert set(block) == {"left_joint_follower_controller", "right_joint_follower_controller"}
    left = block["left_joint_follower_controller"]["ros__parameters"]
    assert left == {
        "target_joint_states_topic_name": "/left/follower/vr/joint_states",
        "sync_after_activation": True,
    }


def test_runtime_parameter_block_requires_an_absolute_target_topic():
    cfg = _sample_config()
    cfg["LEFT"]["target_topic_name"] = "follower/vr/joint_states"
    with pytest.raises(ValueError, match="absolute"):
        mf.build_runtime_parameter_block(cfg)


def test_base_only_runtime_parameter_block_is_empty():
    assert mf.build_runtime_parameter_block(_sample_config(arms_enabled=False)) == {"/**": {}}


def test_collision_behavior_is_requested_for_every_commanded_arm():
    calls = mf.build_collision_behavior_calls(_sample_config())
    assert [c.namespace for c in calls] == ["left", "right"]
    left = calls[0]
    assert left.service == "/left/service_server/set_full_collision_behavior"
    # upper thresholds come from the config; lower ones are the launch-file constants
    assert left.upper_torque_acceleration == [40.0] * 7
    assert left.upper_torque_nominal == [40.0] * 7
    assert left.upper_force_acceleration == [40.0] * 6
    assert left.upper_force_nominal == [40.0] * 6
    assert left.lower_torque_acceleration == mf.LOWER_TORQUE_THRESHOLDS_ACCELERATION
    assert left.lower_force_nominal == mf.LOWER_FORCE_THRESHOLDS_NOMINAL


def test_collision_behavior_defaults_match_follower_launch_py():
    cfg = _sample_config()
    for key in ("LEFT", "RIGHT"):
        for k in ("upper_torque_thresholds_acceleration", "upper_torque_thresholds_nominal",
                  "upper_force_thresholds_acceleration", "upper_force_thresholds_nominal"):
            cfg[key].pop(k, None)
    calls = mf.build_collision_behavior_calls(cfg)
    assert calls[0].upper_torque_nominal == [40.0] * 7
    assert calls[0].upper_force_nominal == [40.0] * 6


def test_no_collision_call_for_an_arm_with_no_controllers():
    assert mf.build_collision_behavior_calls(_sample_config(arms_enabled=False)) == []


_SRC = _PKG / "src" / "joint_follower_controller.cpp"
_HDR = _PKG / "include" / "franka_follower_controllers" / "joint_follower_controller.hpp"


def test_joint_follower_declares_an_arm_prefix_parameter():
    src = _SRC.read_text()
    assert 'auto_declare<std::string>("arm_prefix", "")' in src


def test_joint_follower_prefers_arm_prefix_over_the_namespace():
    src = _SRC.read_text()
    # the parameter must be READ before the namespace fallback runs
    assert src.index('get_parameter("arm_prefix")') < src.index('get_node()->get_namespace()')
    assert 'arm_prefix_ + "_"' in src


def test_joint_follower_header_declares_the_member():
    assert "std::string arm_prefix_;" in _HDR.read_text()
