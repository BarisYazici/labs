"""Fail-closed checks for the unified production fr3_droid deployment."""

from pathlib import Path

import pytest
import yaml


_HERE = Path(__file__).resolve()
DEPLOYMENT = (
    _HERE.parents[4] / "deployments" / "fr3_droid"
    if len(_HERE.parents) > 4
    else Path("/workspace/deployments/fr3_droid")
)
if not DEPLOYMENT.exists():
    pytest.skip("fr3_droid deployment files are not mounted", allow_module_level=True)


def test_production_compose_allows_missing_gpu_endpoint_without_fake_fallback():
    compose = (DEPLOYMENT / "docker-compose.yml").read_text(encoding="utf-8")
    assert compose.count("${GPU_INFER_ENDPOINT:-}") == 2
    assert "${GPU_INFER_ENDPOINT:?" not in compose
    assert "GPU_INFER_ENDPOINT:-fake" not in compose


def test_production_target_registry_is_remote_only():
    config = yaml.safe_load(
        (DEPLOYMENT / "config_data_collection.yml").read_text(encoding="utf-8")
    )["inference"]
    assert config["default_target"] == "remote"
    assert config["targets"] == [
        {
            "name": "remote",
            "endpoint": "${GPU_INFER_ENDPOINT}",
            "type": "remote",
        }
    ]


def test_unified_project_starts_both_sources_and_mux_by_default():
    compose = yaml.safe_load(
        (DEPLOYMENT / "docker-compose.yml").read_text(encoding="utf-8")
    )
    assert compose["name"] == "fr3_droid"
    assert {
        "franka-vr",
        "franka-policy",
        "control-source-mux",
        "data-recorder",
        "data-processor",
        "episode-viz",
    }.issubset(compose["services"])
    assert compose["services"]["franka-robot"]["cpuset"] == "6,7,14,15"
    assert compose["volumes"]["labs_postgres_data"]["name"] == (
        "fr3_station_labs_postgres_data"
    )

    taskfile = yaml.safe_load(
        (DEPLOYMENT / "Taskfile.yml").read_text(encoding="utf-8")
    )
    assert set(taskfile["vars"]["PROFILES"].split(",")) == {
        "robot",
        "cameras",
        "teleop",
        "policy",
    }


def test_station_routes_hardware_targets_through_mux():
    station = yaml.safe_load(
        (DEPLOYMENT / "config_station.yml").read_text(encoding="utf-8")
    )
    assert station["metadata"]["station_id"] == "fr3_station"
    robots = {
        item["id"]: item["config"]
        for item in station["embodiment"]["teleop_robots"]
    }
    assert robots["fr3_arm"]["monitor_topic"] == "/fr3/source/vr/joint_states"
    assert robots["fr3_gripper"]["bridge_enabled"] is False
    assert robots["fr3_gripper"]["monitor_topic"] == (
        "/fr3/follower/gripper/gripper_client/target_gripper_width_percent"
    )


def test_policy_config_uses_remote_endpoint_placeholder():
    text = (DEPLOYMENT / "config_policy.yml").read_text(encoding="utf-8")
    assert "endpoint: ${GPU_INFER_ENDPOINT}" in text
    assert "endpoint: fake" not in text


def test_recorder_cameras_are_ffmpeg_only_and_bitrate_is_explicit():
    recorder = yaml.safe_load(
        (DEPLOYMENT / "config_data_recorder.yml").read_text(encoding="utf-8")
    )
    camera_topics = [
        topic
        for topic in recorder["ros_topics"]
        if topic.startswith(("/exterior_", "/wrist/"))
    ]
    assert len(camera_topics) == 3
    assert all(topic.endswith("/ffmpeg") for topic in camera_topics)

    zed = (DEPLOYMENT / "config_zed_camera.yml").read_text(encoding="utf-8")
    assert "bit_rate: 4194304" in zed
    config = yaml.safe_load(zed)
    general = config["define"]["general"]
    assert general["grab_resolution"] == "HD720"
    assert general["pub_resolution"] == "NATIVE"
    assert general["pub_downscale_factor"] == 4.0
