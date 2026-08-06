"""Tests for DataProcessor._convert_mcap camera-topic discovery guards."""

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from services.data_processor import DataProcessor


def _make_processor() -> DataProcessor:
    """Build a DataProcessor without running __init__ (avoids config/HTTP setup)."""
    processor = DataProcessor.__new__(DataProcessor)
    processor.config = SimpleNamespace(
        av1_preset=8,
        av1_gop_size=2,
        av1_pixel_format="yuv420p",
        av1_threads=0,
        av1_nice=19,
        av1_cpu_affinity=None,
        require_cameras=True,
    )
    return processor


def _patch_mcap_deps(
    monkeypatch: pytest.MonkeyPatch, *, image_topics: list[str], ffmpeg_topics: list[str]
) -> MagicMock:
    fake_reader = MagicMock()
    fake_reader.read_original_metadata.return_value = {}
    fake_reader.discover_image_topics.return_value = image_topics
    fake_reader.discover_ffmpeg_topics.return_value = ffmpeg_topics
    fake_reader.read_messages.return_value = ({}, {})
    fake_reader.read_ffmpeg_packets.return_value = {}

    monkeypatch.setattr("services.data_processor.MCAPReader", MagicMock(return_value=fake_reader))
    monkeypatch.setattr("services.data_processor.VideoEncoder", MagicMock(return_value=MagicMock()))
    monkeypatch.setattr("services.data_processor.MetadataManager", MagicMock(return_value=MagicMock()))
    monkeypatch.setattr("services.data_processor.MCAPWriter", MagicMock(return_value=MagicMock()))
    return fake_reader


def test_zero_camera_topics_raises_and_does_not_produce_video_less_success(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """A silent-camera bag (no FFMPEG or Image topics) must fail loudly.

    This is the guard that keeps a video-less processed episode from ever being marked
    SUCCESS and reaching Step 8's raw-episode deletion.
    """
    processor = _make_processor()
    _patch_mcap_deps(monkeypatch, image_topics=[], ffmpeg_topics=[])

    with pytest.raises(ValueError, match="No camera topics discovered"):
        processor._convert_mcap(tmp_path / "mcap_0.mcap", tmp_path)


def test_ffmpeg_only_topics_do_not_raise(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """At least one FFMPEG camera topic is enough; the guard must not fire."""
    processor = _make_processor()
    fake_reader = _patch_mcap_deps(monkeypatch, image_topics=[], ffmpeg_topics=["/cam/ffmpeg"])
    fake_reader.read_ffmpeg_packets.return_value = {"/cam/ffmpeg": []}

    input_mcap = tmp_path / "mcap_0.mcap"
    input_mcap.write_bytes(b"fake")

    # No packets were actually returned, so the topic is skipped during repackaging -- but
    # the zero-topics guard under test here must not be what fires, since one FFMPEG topic
    # was discovered.
    metadata = processor._convert_mcap(input_mcap, tmp_path)
    assert metadata.error_message is None


def test_image_only_topics_do_not_raise_zero_topics_guard(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """At least one raw Image camera topic is enough; the guard must not fire."""
    processor = _make_processor()
    fake_reader = _patch_mcap_deps(monkeypatch, image_topics=["/cam/image"], ffmpeg_topics=[])
    fake_reader.read_messages.return_value = ({"/cam/image": []}, {})

    input_mcap = tmp_path / "mcap_0.mcap"
    input_mcap.write_bytes(b"fake")

    # No frames were captured for the topic, so it is skipped during encoding but the
    # conversion otherwise proceeds -- it must not hit the zero-topics guard.
    metadata = processor._convert_mcap(input_mcap, tmp_path)
    assert metadata.error_message is None
