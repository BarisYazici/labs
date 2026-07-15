from collections.abc import Callable
from unittest.mock import MagicMock

from configs.station import StationConfig
from models.db import DeviceDB, DeviceTypeDB
from services.device_monitor import VR_HEADSET_DEVICE_ID, DeviceMonitor


def _make_monitor(station_config: StationConfig) -> DeviceMonitor:
    return DeviceMonitor(config=MagicMock(), station_config=station_config, repo_factory=MagicMock())


def _upserted_ids(repo: MagicMock) -> list[str]:
    return [call.kwargs["device_id"] for call in repo.upsert.call_args_list]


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
