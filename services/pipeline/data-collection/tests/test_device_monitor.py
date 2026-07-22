from collections.abc import Callable
from unittest.mock import MagicMock

from configs.station import StationConfig, TeleopRobotConfig
from models.db import DeviceDB, DeviceTypeDB
from services.device_monitor import VR_HEADSET_DEVICE_ID, DeviceMonitor


def _make_monitor(station_config: StationConfig) -> DeviceMonitor:
    return DeviceMonitor(config=MagicMock(), station_config=station_config, repo_factory=MagicMock())


def _upserted_ids(repo: MagicMock) -> list[str]:
    return [call.kwargs["device_id"] for call in repo.upsert.call_args_list]


def _teleop_device(station_config: StationConfig, index: int) -> DeviceDB:
    teleop_robot = station_config.embodiment.teleop_robots[index]
    return DeviceDB(
        id=teleop_robot.id,
        type=DeviceTypeDB.TELEOP_ROBOT,
        config=teleop_robot.config.model_dump(),
    )


def test_sync_config_registers_vr_headset_for_franka_vr_leader(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    repo = MagicMock()
    _make_monitor(make_station_config("franka_vr"))._sync_config_to_db(repo)
    assert _upserted_ids(repo) == ["fr3_arm", "fr3_gripper", VR_HEADSET_DEVICE_ID]


def test_sync_config_registers_single_vr_headset_keyed_on_first_vr_leader_topic(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    repo = MagicMock()
    _make_monitor(make_station_config("franka_vr"))._sync_config_to_db(repo)
    vr_calls = [call for call in repo.upsert.call_args_list if call.kwargs["device_id"] == VR_HEADSET_DEVICE_ID]
    assert len(vr_calls) == 1  # arm + gripper share one headset -> one chip
    config = vr_calls[0].kwargs["config"]
    assert config["leader_topic"] == "/fr3/leader/vr/cartesian_pose"
    assert config["follower_topic"] == ""


def test_sync_config_skips_vr_headset_for_gello_leader(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    repo = MagicMock()
    _make_monitor(make_station_config("gello"))._sync_config_to_db(repo)
    assert VR_HEADSET_DEVICE_ID not in _upserted_ids(repo)


def test_vr_headset_device_monitors_only_the_leader_topic(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    monitor = _make_monitor(make_station_config("franka_vr"))
    vr_config = monitor._vr_headset_monitor_config()
    assert vr_config is not None
    device = DeviceDB(id=VR_HEADSET_DEVICE_ID, type=DeviceTypeDB.TELEOP_ROBOT, config=vr_config.model_dump())
    assert monitor.get_configured_topics(device) == ["/fr3/leader/vr/cartesian_pose"]


def test_vr_headset_ignores_source_monitor_topic(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    station_config = make_station_config("franka_vr")
    station_config.embodiment.teleop_robots[0].config.monitor_topic = "/fr3/follower/vr/joint_states"
    monitor = _make_monitor(station_config)

    vr_config = monitor._vr_headset_monitor_config()
    assert vr_config is not None
    device = DeviceDB(id=VR_HEADSET_DEVICE_ID, type=DeviceTypeDB.TELEOP_ROBOT, config=vr_config.model_dump())

    assert monitor.get_configured_topics(device) == ["/fr3/leader/vr/cartesian_pose"]


def _inference_style_station_config() -> StationConfig:
    """Station with policy follower monitor topics and VR headset registration disabled."""
    return StationConfig(
        metadata={"station_id": "fr3_inference"},
        embodiment={
            "register_vr_headset": False,
            "teleop_robots": [
                {
                    "id": "fr3_arm",
                    "type": "TELEOP_ROBOT",
                    "config": {
                        "namespace": "fr3",
                        "ros_message_type": "geometry_msgs/PoseStamped",
                        "leader_topic": "/fr3/leader/vr/cartesian_pose",
                        "leader_device": "franka_vr",
                        "monitor_topic": "/fr3/follower/vr/joint_states",
                        "follower_topic": "/fr3/follower/vr/cartesian_pose",
                        "follower_device": "franka_fr3",
                    },
                },
                {
                    "id": "fr3_gripper",
                    "type": "TELEOP_ROBOT",
                    "config": {
                        "namespace": "fr3",
                        "ros_message_type": "std_msgs/Float32",
                        "leader_topic": "/fr3/leader/gripper/gripper_client/target_gripper_width_percent",
                        "leader_device": "franka_vr",
                        "monitor_topic": "/fr3/follower/gripper/gripper_client/target_gripper_width_percent",
                        "follower_topic": "/fr3/follower/gripper/gripper_client/target_gripper_width_percent",
                        "follower_device": "robotiq_2f_85",
                    },
                },
            ],
        },
    )


def test_inference_arm_uses_explicit_monitor_topic_first() -> None:
    station_config = _inference_style_station_config()
    monitor = _make_monitor(station_config)

    assert monitor.get_configured_topics(_teleop_device(station_config, 0)) == [
        "/fr3/follower/vr/joint_states",
        "/fr3/follower/vr/cartesian_pose",
    ]


def test_inference_gripper_uses_monitor_topic_first_without_duplicates() -> None:
    station_config = _inference_style_station_config()
    monitor = _make_monitor(station_config)

    assert monitor.get_configured_topics(_teleop_device(station_config, 1)) == [
        "/fr3/follower/gripper/gripper_client/target_gripper_width_percent"
    ]


def test_topics_for_teleop_leader_first_without_monitor_topic(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    monitor = _make_monitor(make_station_config("franka_vr"))
    arm_cfg = TeleopRobotConfig.model_validate(
        make_station_config("franka_vr").embodiment.teleop_robots[0].config.model_dump()
    )
    assert monitor._topics_for_teleop(arm_cfg)[0] == "/fr3/leader/vr/cartesian_pose"


def test_sync_config_skips_vr_headset_for_inference_style_config() -> None:
    repo = MagicMock()
    _make_monitor(_inference_style_station_config())._sync_config_to_db(repo)
    assert _upserted_ids(repo) == ["fr3_arm", "fr3_gripper"]
    assert VR_HEADSET_DEVICE_ID not in _upserted_ids(repo)
