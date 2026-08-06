from pathlib import Path
from typing import Any

import pytest

from configs.data_processor import DataProcessorConfig
from services.mcap_conversion_core import convert_mcap


class EmptyReader:
    def read_original_metadata(self) -> dict[str, str]:
        return {"station_id": "fr3_mobile_duo"}

    def discover_image_topics(self) -> list[str]:
        return []

    def discover_ffmpeg_topics(self) -> list[str]:
        return []

    def read_messages(
        self, image_topics: list[str], exclude_topics: list[str] | None = None
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        return {}, {"/left/follower/gripper/joint_states": [{"t": 1}]}

    def read_ffmpeg_packets(self, topics: list[str]) -> dict[str, Any]:
        return {}


class RecordingWriter:
    def __init__(self) -> None:
        self.written: tuple[Any, Any, Any, Any] | None = None

    def write_converted_mcap(
        self,
        converted_video_data: dict[str, Any],
        non_image_data: dict[str, Any],
        metadata: dict[str, Any],
        original_metadata: dict[str, Any],
    ) -> None:
        self.written = (converted_video_data, non_image_data, metadata, original_metadata)


class StubMetadata:
    def generate_metadata(
        self,
        image_data: dict[str, Any],
        converted_video_data: dict[str, Any],
        conversion_config: dict[str, Any],
        episode_context: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        return {"cameras": list(converted_video_data)}


def test_zero_camera_bag_still_fails_loudly_by_default() -> None:
    with pytest.raises(ValueError, match="No camera topics discovered"):
        convert_mcap(
            EmptyReader(), object(), StubMetadata(), RecordingWriter(),
            Path("/tmp/x.mcap"), {},  # noqa: S108
        )


def test_zero_camera_bag_is_a_valid_episode_when_allowed() -> None:
    writer = RecordingWriter()
    result = convert_mcap(
        EmptyReader(), object(), StubMetadata(), writer,
        Path("/tmp/x.mcap"), {}, allow_no_cameras=True,  # noqa: S108
    )
    assert result.converted_video_data == {}
    assert result.total_frame_count == 0
    assert result.used_topics == []
    assert result.non_image_data["/left/follower/gripper/joint_states"] == [{"t": 1}]
    assert writer.written is not None  # the processed MCAP is still written


def test_require_cameras_defaults_to_true() -> None:
    assert DataProcessorConfig().require_cameras is True
