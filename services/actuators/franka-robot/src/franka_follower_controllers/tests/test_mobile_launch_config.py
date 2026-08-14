"""ROS-free contract tests for the mobile controller config + launch helpers."""
from pathlib import Path
import sys

import yaml

_PKG = Path(__file__).parents[1]
sys.path.insert(0, str(_PKG / "launch"))

CONFIG = _PKG / "config" / "mobile_follower_controllers.yaml"
SINGLE_ARM_CONFIG = _PKG / "config" / "follower_controllers.yaml"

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
        # collision_avoidance.cross_arm.enabled is deployment-owned too: it drives
        # which state interfaces the follower CLAIMS, and a claimed-but-unavailable
        # interface makes the controller_manager reject the activation outright. It
        # must live in exactly one file -- duplicated, the static YAML would win
        # (parameter_overrides are applied after the spawner's --params-file) and
        # cross_arm_collision:=false would be silently ignored.
        assert "enabled" not in params["collision_avoidance"]["cross_arm"]
        # ... while the geometry it needs when enabled stays static.
        assert params["collision_avoidance"]["cross_arm"]["other_arm_prefix"]
        assert params["collision_avoidance"]["cross_arm"]["other_mount_transform"]


def test_collision_avoidance_carries_an_authority_budget():
    # Per-pair saturation (k * 2 * d_active) does not bound the sum over ~96
    # pairs, so both budget knobs must be set explicitly rather than left to the
    # controller defaults.
    cfg = _cfg()
    for side in ("left", "right"):
        ca = cfg[f"{side}_joint_follower_controller"]["ros__parameters"]["collision_avoidance"]
        assert ca["enabled"] is True
        assert 0.0 < ca["scale"] <= 1.0
        assert len(ca["tau_max"]) == 7
        assert all(v > 0.0 for v in ca["tau_max"])
        # Effective ceiling must stay well under the follower's own torque_limits,
        # or the repeller could rail the command away from the teleop target.
        limits = cfg[f"{side}_joint_follower_controller"]["ros__parameters"]["torque_limits"]
        for cap, limit in zip(ca["tau_max"], limits):
            assert cap * ca["scale"] < 0.1 * limit
        # The two rigid-by-construction pairs that can only ever contribute zero
        # torque while pinning the min_gap diagnostic.
        assert "base_column:base_column" in ca["pairs_excluded"]
        assert "base_column:spine_column_yp" in ca["pairs_excluded"]
        assert "base_column:spine_column_yn" in ca["pairs_excluded"]


def test_impedance_is_evaluated_at_the_bare_flange_on_both_arms():
    # Nothing is bolted to either flange on this rig, so the Jacobian that maps
    # cartesian_stiffness into joint space must be evaluated at the flange. "tcp"
    # would shift it to panda_hand_tcp = flange + 0.1034 m -- a lever arm through
    # a link that is not on the robot.
    cfg = _cfg()
    for side in ("left", "right"):
        params = cfg[f"{side}_joint_follower_controller"]["ros__parameters"]
        assert params["jacobian_frame"] == "flange"
        # parseJacobianFrame leaves apply_tcp_offset false for "flange", so this
        # is inert either way; pinned at 0.0 so that restoring the frame for the
        # Robotiq grippers without also measuring the new offset cannot silently
        # reinstate the Panda-hand number.
        assert params["tcp_z_offset"] == 0.0


def test_the_shared_single_arm_config_keeps_droid_tcp_parity():
    # fr3_droid runs a Panda hand and stays on panda_hand_tcp for DROID/polymetis
    # parity. The bare-flange choice above is mobile-duo-only and must not leak
    # into the config the single-arm deployment loads.
    params = yaml.safe_load(SINGLE_ARM_CONFIG.read_text())["/**"]
    params = params["joint_follower_controller"]["ros__parameters"]
    assert params["jacobian_frame"] == "tcp"
    assert params["tcp_z_offset"] == 0.1034


def test_the_hand_capsule_still_covers_absent_gripper_hardware():
    # Phantom padding is the CONSERVATIVE direction and is kept deliberately, so
    # pin it: shrinking it to "match" the bare flange would remove real margin
    # the moment the Robotiq grippers are fitted. All four blocks carry the same
    # capsule (both followers' collision_avoidance and both gravity-comp
    # self-collision models).
    cfg = _cfg()
    blocks = []
    for side in ("left", "right"):
        follower = cfg[f"{side}_joint_follower_controller"]["ros__parameters"]
        blocks.append(follower["collision_avoidance"]["capsules"]["hand"])
        gc = cfg[f"{side}_safe_gravity_compensation_controller"]["ros__parameters"]
        blocks.append(gc["capsules"]["hand"])
    assert len(blocks) == 4
    for hand in blocks:
        assert hand == {
            "frame": "flange",
            "p_a": [0.0, 0.0, 0.0],
            "p_b": [0.0, 0.0, 0.10],
            "radius": 0.09,
        }
        # 0.10 m axis + 0.09 m cap = 0.19 m of envelope past the bare flange.
        assert abs(hand["p_b"][2] + hand["radius"] - 0.19) < 1e-12


def test_the_cartesian_box_is_replaced_not_merely_left_on():
    cfg = _cfg()
    for side in ("left", "right"):
        params = cfg[f"{side}_joint_follower_controller"]["ros__parameters"]
        assert params["cartesian_box_active"] is False
        assert params["safety_controller_active"] is True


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
        "collision_avoidance": {"cross_arm": {"enabled": True}},
    }


def test_cross_arm_collision_defaults_on_and_can_be_turned_off_for_both_arms():
    # Single-arm degraded mode: with a sibling FR3 powered off, its robot_model
    # state interfaces never appear, and the controller_manager refuses to activate
    # ANY controller that lists an unavailable interface -- so this switch is what
    # keeps one dead arm from grounding the other.
    for requested in (True, False):
        block = mf.build_runtime_parameter_block(_sample_config(), requested)["/**"]
        assert set(block) == {"left_joint_follower_controller", "right_joint_follower_controller"}
        for name in block:
            params = block[name]["ros__parameters"]
            assert params["collision_avoidance"]["cross_arm"]["enabled"] is requested
            # Nested, not a dotted scalar key: rcl_yaml_param_parser builds
            # parameter names from YAML nesting, so a flat
            # "collision_avoidance.cross_arm.enabled" key would not resolve.
            assert "collision_avoidance.cross_arm.enabled" not in params


def test_cross_arm_collision_launch_argument_is_declared_with_a_safe_default():
    described = {
        entity.name: entity
        for entity in mf.generate_launch_description().entities
        if hasattr(entity, "name") and hasattr(entity, "default_value")
    }
    assert "cross_arm_collision" in described
    assert described["cross_arm_collision"].default_value[0].text == "true"


@pytest.mark.parametrize("text,expected", [
    ("true", True), ("True", True), ("1", True), ("yes", True),
    ("false", False), ("False", False), ("0", False), ("no", False),
])
def test_bool_argument_parses_the_accepted_spellings(text, expected):
    assert mf.parse_bool_argument(text, "cross_arm_collision") is expected


def test_bool_argument_rejects_a_typo_instead_of_defaulting_to_false():
    # A `value.lower() == "true"` check would read "fasle" as false and silently
    # drop a safety feature.
    with pytest.raises(ValueError, match="cross_arm_collision"):
        mf.parse_bool_argument("fasle", "cross_arm_collision")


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


def test_flange_is_a_jacobian_frame_the_controller_accepts_without_an_offset():
    # parseJacobianFrame is FATAL on an unrecognised name, so a config-only frame
    # change is only safe if the branch exists -- and it has to be one of the
    # branches that leaves apply_tcp_offset false, or tcp_z_offset would still be
    # transported into the Jacobian in calculateTauDGains_.
    src = _SRC.read_text()
    tcp_branch = src.index('if (frame_name == "tcp") {')
    flange_branch = src.index('if (frame_name == "flange"')
    assert tcp_branch < flange_branch
    assert "apply_tcp_offset = true" in src[tcp_branch:flange_branch]
    flange_body = src[flange_branch:src.index("}", src.index("return", flange_branch))]
    assert "apply_tcp_offset" not in flange_body
    # The transport itself must stay gated on the flag.
    assert "if (apply_tcp_offset_) {" in src


#  Minimal stand-in for the shape mock_base_component transforms: the base's
#  ros2_control component as the upstream xacro renders it, plus one arm component
#  that must come through untouched.
_DUO_URDF = """<?xml version="1.0"?>
<robot name="mobile_fr3_duo_v0_2">
  <ros2_control is_async="True" name="TmrHardware" type="system">
    <properties>
      <async manage_overruns="false" thread_priority="50"/>
    </properties>
    <hardware>
      <param name="version">1.1.0</param>
      <plugin>franka_hardware/FrankaHardwareInterface</plugin>
      <param name="robot_ip">172.16.16.10</param>
    </hardware>
    <joint name="swerve_joint"><command_interface name="velocity"/></joint>
  </ros2_control>
  <ros2_control is_async="True" name="left_FrankaHardwareInterface" type="system">
    <hardware>
      <plugin>franka_hardware/FrankaHardwareInterface</plugin>
      <param name="robot_ip">172.16.16.12</param>
    </hardware>
  </ros2_control>
</robot>
"""


def _components(xml_text):
    from xml.etree import ElementTree
    root = ElementTree.fromstring(xml_text)
    return {e.get("name"): e for e in root.iter("ros2_control")}


def test_mock_base_component_swaps_only_the_base_plugin():
    """Both arms must stay on real FCI -- that is the whole point of arms-only."""
    out = _components(mf.mock_base_component(_DUO_URDF))
    base = out["TmrHardware"].find("hardware")
    assert base.find("plugin").text == "mock_components/GenericSystem"
    # GenericSystem rejects parameters it does not know, so robot_ip et al must go.
    assert base.findall("param") == []
    # The arm component is untouched, including its real robot_ip.
    arm = out["left_FrankaHardwareInterface"].find("hardware")
    assert arm.find("plugin").text == "franka_hardware/FrankaHardwareInterface"
    assert arm.find("param").get("name") == "robot_ip"


def test_mock_base_component_drops_the_async_thread_for_the_mocked_base():
    """A detached 1 kHz RT thread for an FCI link that no longer exists."""
    out = _components(mf.mock_base_component(_DUO_URDF))
    assert out["TmrHardware"].get("is_async") is None
    assert out["TmrHardware"].findall("properties") == []
    # ...and the arm keeps its async block.
    assert out["left_FrankaHardwareInterface"].get("is_async") == "True"


def test_mock_base_component_preserves_the_base_joints():
    """GenericSystem mirrors commands to states, so the joints must survive."""
    out = _components(mf.mock_base_component(_DUO_URDF))
    assert [j.get("name") for j in out["TmrHardware"].iter("joint")] == ["swerve_joint"]


def test_mock_base_component_refuses_an_unrecognised_description():
    """Fail loud rather than ship a half-transformed URDF to a 1 kHz torque loop."""
    import pytest
    with pytest.raises(RuntimeError, match="exactly one"):
        mf.mock_base_component('<robot name="x"><ros2_control name="Other" type="system"/></robot>')


def test_arms_only_config_mocks_the_base_and_keeps_real_arm_ips():
    deployment = _PKG.parents[4] / "deployments" / "fr3_mobile_duo"
    arms_only = yaml.safe_load((deployment / "config_franka_robot_arms_only.yml").read_text())
    default = yaml.safe_load((deployment / "config_franka_robot.yml").read_text())

    assert arms_only["BASE"]["mock_base_hardware"] is True
    # NOT the global mock flag -- that one would mock the arms too.
    assert arms_only["BASE"]["mock_hardware"] is False
    assert arms_only["BASE"]["swerve_enabled"] is False
    for arm in ("LEFT", "RIGHT"):
        assert arms_only[arm]["robot_ip"] == default[arm]["robot_ip"]
        assert arms_only[arm]["controller_names"] == default[arm]["controller_names"]
    # The default config must NOT carry the mock: a real base is the normal case.
    assert default["BASE"].get("mock_base_hardware", False) is False
