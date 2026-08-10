import pytest

from configs.station import StationConfig
from services.platform_registry import (
    PlatformRegistry,
    RegistryConfigError,
    UnknownUnitError,
    build_platform_registry,
)


def _station(teleop_robots, platform=None):
    embodiment = {"teleop_robots": teleop_robots}
    if platform is not None:
        embodiment["platform"] = platform
    return StationConfig(metadata={"station_id": "test"}, embodiment=embodiment)


def _arm(robot_id, namespace, follower_device="franka_fr3"):
    return {
        "id": robot_id,
        "type": "TELEOP_ROBOT",
        "config": {
            "namespace": namespace,
            "ros_message_type": "geometry_msgs/PoseStamped",
            "leader_topic": f"/{namespace}/leader/vr/cartesian_pose",
            "leader_device": "franka_vr",
            "follower_topic": f"/{namespace}/follower/vr/cartesian_pose",
            "follower_device": follower_device,
        },
    }


def test_single_arm_registry_is_the_fr3_droid_degenerate_case():
    registry = build_platform_registry(_station([_arm("fr3_arm", "fr3")]))
    assert registry.arm_names == ("fr3",)
    arm = registry.arm("fr3")
    assert arm.mux_node == "/fr3/control_source_mux"
    assert arm.coordinator_namespace == "/fr3/controller_coordinator"
    assert arm.state_topic == "/fr3/controller_coordinator/state"
    assert arm.mux_status_topic == "/fr3/control_source_mux/status"
    assert registry.has_spine is False
    assert registry.has_base is False
    assert registry.inference_enabled is True


def test_two_arms_keep_declaration_order_and_deduplicate_namespaces():
    registry = build_platform_registry(
        _station(
            [
                _arm("left_arm", "left"),
                _arm("left_gripper", "left", follower_device="robotiq_2f_85"),
                _arm("right_arm", "right"),
                _arm("right_gripper", "right", follower_device="robotiq_2f_85"),
            ],
            platform={"spine": True, "base": True, "inference": False},
        )
    )
    assert registry.arm_names == ("left", "right")
    assert registry.has_spine is True
    assert registry.has_base is True
    assert registry.inference_enabled is False


def test_platform_block_absent_means_no_spine_no_base_but_inference_on():
    registry = build_platform_registry(_station([_arm("fr3_arm", "fr3")]))
    assert (registry.has_spine, registry.has_base, registry.inference_enabled) == (False, False, True)


def test_missing_teleop_robots_fails_loudly():
    with pytest.raises(RegistryConfigError, match="embodiment.teleop_robots"):
        build_platform_registry(StationConfig(metadata={"station_id": "t"}, embodiment={}))


def test_no_franka_arm_entries_fails_loudly():
    with pytest.raises(RegistryConfigError, match="follower_device"):
        build_platform_registry(_station([_arm("g", "left", follower_device="robotiq_2f_85")]))


def test_unknown_arm_lookup_raises():
    registry = build_platform_registry(_station([_arm("fr3_arm", "fr3")]))
    with pytest.raises(UnknownUnitError, match="right"):
        registry.arm("right")


def test_controller_layout_defaults_reproduce_the_stock_franka_ros2_names():
    """fr3_droid declares no layout keys and must keep the per-arm CM + bare broadcaster."""
    arm = build_platform_registry(_station([_arm("fr3_arm", "fr3")])).arm("fr3")
    assert arm.controller_manager_namespace == "/fr3/controller_manager"
    assert arm.robot_state_broadcaster == "franka_robot_state_broadcaster"
    # No hardware component is guessed: the fault-reset flow skips the
    # re-activation step entirely rather than address a name nobody vouched for.
    assert arm.hardware_component is None


def test_controller_layout_defaults_hold_when_a_platform_block_exists_without_them():
    """Declaring a spine/base must not silently change the controller layout."""
    arm = build_platform_registry(
        _station([_arm("fr3_arm", "fr3")], platform={"spine": True, "base": True})
    ).arm("fr3")
    assert arm.controller_manager_namespace == "/fr3/controller_manager"
    assert arm.robot_state_broadcaster == "franka_robot_state_broadcaster"
    assert arm.hardware_component is None


def test_single_controller_manager_layout_is_taken_from_station_config():
    """fr3_mobile_duo: ONE root CM, so controller names must carry the arm prefix."""
    registry = build_platform_registry(
        _station(
            [_arm("left_arm", "left"), _arm("right_arm", "right")],
            platform={
                "spine": True,
                "base": True,
                "inference": False,
                "controller_manager_namespace": "/controller_manager",
                "robot_state_broadcaster": "{arm}_franka_robot_state_broadcaster",
                "hardware_component": "{arm}_FrankaHardwareInterface",
            },
        )
    )
    assert registry.arm("left").controller_manager_namespace == "/controller_manager"
    assert registry.arm("right").controller_manager_namespace == "/controller_manager"
    assert registry.arm("left").robot_state_broadcaster == "left_franka_robot_state_broadcaster"
    assert registry.arm("right").robot_state_broadcaster == "right_franka_robot_state_broadcaster"
    assert registry.arm("left").hardware_component == "left_FrankaHardwareInterface"
    assert registry.arm("right").hardware_component == "right_FrankaHardwareInterface"
    # The coordinator/mux surfaces are unaffected by the controller layout.
    assert registry.arm("left").coordinator_namespace == "/left/controller_coordinator"


def test_unsupported_placeholder_in_a_layout_template_fails_loudly():
    with pytest.raises(RegistryConfigError, match="robot_state_broadcaster"):
        build_platform_registry(
            _station(
                [_arm("fr3_arm", "fr3")],
                platform={"robot_state_broadcaster": "{namespace}_franka_robot_state_broadcaster"},
            )
        )


def test_unsupported_placeholder_in_the_hardware_component_template_fails_loudly():
    with pytest.raises(RegistryConfigError, match="hardware_component"):
        build_platform_registry(
            _station(
                [_arm("fr3_arm", "fr3")],
                platform={"hardware_component": "{namespace}_FrankaHardwareInterface"},
            )
        )


def test_an_unprefixed_hardware_component_name_needs_no_placeholder():
    """A single-arm rig can name its component literally, {arm} is optional."""
    registry = build_platform_registry(
        _station([_arm("fr3_arm", "fr3")], platform={"hardware_component": "FrankaHardwareInterface"})
    )
    assert registry.arm("fr3").hardware_component == "FrankaHardwareInterface"


def test_registry_is_hashable_and_frozen():
    registry = build_platform_registry(_station([_arm("fr3_arm", "fr3")]))
    assert isinstance(registry, PlatformRegistry)
    with pytest.raises(Exception):
        registry.arms = ()  # type: ignore[misc]
