"""Tests for MCAPReader.read_ffmpeg_packets fail-loud behavior on malformed packets."""

from collections.abc import Iterator
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest

from services.mcap_reader import MCAPReader


class _FakeReader:
    """Stand-in for mcap.reader.McapReader that yields one fixed sequence of decoded messages."""

    def __init__(self, decoded_messages: list[tuple[Any, Any, Any, Any]]) -> None:
        self._decoded_messages = decoded_messages

    def iter_decoded_messages(self) -> Iterator[tuple[Any, Any, Any, Any]]:
        yield from self._decoded_messages


def _schema(name: str) -> SimpleNamespace:
    return SimpleNamespace(name=name)


def _channel(topic: str) -> SimpleNamespace:
    return SimpleNamespace(topic=topic, message_encoding="cdr")


def _message(log_time: int = 1, publish_time: int = 1) -> SimpleNamespace:
    return SimpleNamespace(log_time=log_time, publish_time=publish_time)


def _good_ros_message() -> SimpleNamespace:
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0), frame_id="cam"),
        width=64,
        height=48,
        encoding="libx264",
        pts=0,
        flags=1,
        is_bigendian=0,
        data=b"\x00\x01",
    )


def test_read_ffmpeg_packets_raises_on_malformed_packet(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """A single undecodable/malformed FFMPEGPacket must fail loudly, not silently desync frames."""
    topic = "/cam/ffmpeg"
    schema = _schema("ffmpeg_image_transport_msgs/msg/FFMPEGPacket")
    channel = _channel(topic)

    good = (schema, channel, _message(1), _good_ros_message())
    # Malformed: header is None, so accessing ros_message.header.stamp.sec raises AttributeError.
    malformed_ros_message = SimpleNamespace(header=None)
    malformed = (schema, channel, _message(2), malformed_ros_message)

    fake_reader = _FakeReader([good, malformed])
    monkeypatch.setattr(
        "services.mcap_reader.mcap.reader.make_reader",
        lambda *args, **kwargs: fake_reader,
    )

    mcap_path = tmp_path / "mcap_0.mcap"
    mcap_path.write_bytes(b"fake")
    reader = MCAPReader(mcap_path)

    with pytest.raises(AttributeError):
        reader.read_ffmpeg_packets([topic])


def test_read_ffmpeg_packets_succeeds_when_all_packets_well_formed(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """Sanity check: a fully well-formed stream still reads all packets without raising."""
    topic = "/cam/ffmpeg"
    schema = _schema("ffmpeg_image_transport_msgs/msg/FFMPEGPacket")
    channel = _channel(topic)

    messages = [(schema, channel, _message(i), _good_ros_message()) for i in range(3)]
    fake_reader = _FakeReader(messages)
    monkeypatch.setattr(
        "services.mcap_reader.mcap.reader.make_reader",
        lambda *args, **kwargs: fake_reader,
    )

    mcap_path = tmp_path / "mcap_0.mcap"
    mcap_path.write_bytes(b"fake")
    reader = MCAPReader(mcap_path)

    packet_data = reader.read_ffmpeg_packets([topic])
    assert len(packet_data[topic]) == 3
