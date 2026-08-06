from pathlib import Path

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
