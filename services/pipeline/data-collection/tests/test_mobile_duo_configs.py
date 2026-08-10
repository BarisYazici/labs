from pathlib import Path

import yaml

from configs.data_collection import DataCollectionConfig
from configs.station import StationConfig
from services.platform_registry import build_platform_registry

REPO_ROOT = Path(__file__).resolve().parents[4]
DEPLOYMENT = REPO_ROOT / "deployments" / "fr3_mobile_duo"


def test_mobile_station_config_parses_into_the_expected_registry():
    station = StationConfig.from_yaml(str(DEPLOYMENT / "config_station.yml"))
    registry = build_platform_registry(station)
    assert registry.arm_names == ("left", "right")
    assert registry.has_spine is True
    assert registry.has_base is True
    assert registry.inference_enabled is False
    assert registry.arm("left").mux_node == "/left/control_source_mux"
    assert registry.arm("right").state_topic == "/right/controller_coordinator/state"
    # ONE root controller_manager over the combined URDF (config_controller_coordinator.yml
    # sets the same override for both coordinators), hence globally unique controller
    # names (mobile_follower_controllers.yaml's left_/right_ prefixed broadcasters).
    for name in ("left", "right"):
        assert registry.arm(name).controller_manager_namespace == "/controller_manager"
        assert registry.arm(name).robot_state_broadcaster == f"{name}_franka_robot_state_broadcaster"
        # franka_description common/franka_arm.ros2_control.xacro:
        # <ros2_control name="${arm_prefix}FrankaHardwareInterface"> with arm_prefix
        # "left_"/"right_". This is the component a reflex deactivates, and the arm
        # fault-reset re-activates it before touching the coordinator.
        assert registry.arm(name).hardware_component == f"{name}_FrankaHardwareInterface"
    # The mux is the authoritative publisher of the arm hardware target, so every
    # entry keeps its bridge off and names the mux's real output topic.
    for robot in station.embodiment.teleop_robots:
        assert robot.config.bridge_enabled is False, robot.id
    arms = {r.id: r.config for r in station.embodiment.teleop_robots if r.config.follower_device == "franka_fr3"}
    assert arms["left_arm"].follower_topic == "/left/follower/vr/joint_states"
    assert arms["right_arm"].follower_topic == "/right/follower/vr/joint_states"


def test_mobile_station_declares_no_camera_observer_devices():
    station = StationConfig.from_yaml(str(DEPLOYMENT / "config_station.yml"))
    types = {device.type for device in station.embodiment.observer_devices or []}
    assert "ZED_CAMERA" not in types
    assert "REALSENSE_CAMERA" not in types


def test_mobile_station_id_is_distinct_from_fr3_droid():
    station = StationConfig.from_yaml(str(DEPLOYMENT / "config_station.yml"))
    assert station.metadata.station_id == "fr3_mobile_duo"


def test_mobile_data_collection_config_uses_the_non_colliding_ports():
    config = DataCollectionConfig.from_yaml(DEPLOYMENT / "config_data_collection.yml")
    assert config.url == "0.0.0.0:3011"
    assert ":5434/" in config.database_url
    assert "postgres-mobile" in config.restart_excluded_containers


def test_mobile_data_collection_config_declares_no_inference_section():
    raw = (DEPLOYMENT / "config_data_collection.yml").read_text(encoding="utf-8")
    assert "\ninference:" not in raw


def _recorder_config():
    with open(DEPLOYMENT / "config_data_recorder.yml", encoding="utf-8") as handle:
        return yaml.safe_load(handle)


def test_recorder_binds_the_mobile_port_and_shares_the_data_root():
    config = _recorder_config()
    assert config["url"] == "0.0.0.0:3012"
    assert config["output_path"] == "/workspace/data/raw_episodes"


def test_recorder_records_both_arms_both_grippers_and_the_base():
    topics = set(_recorder_config()["ros_topics"])
    for arm in ("left", "right"):
        assert f"/{arm}_franka_robot_state_broadcaster/measured_joint_states" in topics
        assert f"/{arm}_franka_robot_state_broadcaster/current_pose" in topics
        assert f"/{arm}/follower/gripper/joint_states" in topics
        assert f"/{arm}/follower/gripper/gripper_client/target_gripper_width_percent" in topics
        assert f"/{arm}/follower/vr/joint_states" in topics
    assert "/joint_states" in topics
    assert "/swerve_drive_controller/cmd_vel_out" in topics
    assert "/swerve_drive_controller/odom" in topics


def test_recorder_records_the_spine_via_the_action_feedback_topic():
    # The recorder subscribes to topics only; the spine's position is available as
    # the move_absolute action's feedback topic, so no polling bridge is needed.
    topics = set(_recorder_config()["ros_topics"])
    assert "/franka_spine_node/move_absolute/_action/feedback" in topics


def test_recorder_declares_no_camera_topics():
    topics = _recorder_config()["ros_topics"]
    assert topics, "ros_topics must not be empty (data-recorder refuses to start)"
    assert not [topic for topic in topics if "image" in topic or "ffmpeg" in topic or "zed" in topic]


def _data_processor_config():
    with open(DEPLOYMENT / "config_data_processor.yml", encoding="utf-8") as handle:
        return yaml.safe_load(handle)


def test_data_processor_config_disables_require_cameras():
    # Carried requirement from Task 10's review: this rig has no cameras configured,
    # so the data-processor's default fail-loud-on-no-cameras guard must be disabled
    # here or the (camera-less) episode pipeline breaks before it starts.
    config = _data_processor_config()
    assert config["data_processor"]["require_cameras"] is False
    assert config["data_processor"]["raw_data_path"] == "/workspace/data/raw_episodes"
