"""Integration test for mcap_episode_reader.read_episode against a real PROCESSED episode MCAP.

Gated behind the EPISODE_PROCESSED_MCAP env var (path to a real processed episode .mcap file,
e.g. under `processed_episodes/2026/07/10/<uuid>/mcap/*.mcap`), following the same skip-if-unset
pattern as the EPISODE_MCAP-gated raw-bag test in test_mcap_episode_reader.py.

Run against a real bag, e.g.:

    EPISODE_PROCESSED_MCAP=$(ls ../../../data/processed_episodes/2026/07/10/*/mcap/*.mcap | head -1) \\
        uv run pytest tests/test_mcap_episode_reader_processed.py -v

IMPORTANT CODEC FINDING: the task brief for this test assumed processed bags always carry
codec="av1". Investigation of every real processed .mcap on this machine (45 files under
processed_episodes/) shows they are all codec="h264" instead. Why: the FR3 station's ZED cameras
publish already-H.264-encoded `ffmpeg_image_transport_msgs/FFMPEGPacket`, and data-processor's
FFMPEGPacket path (`ffmpeg_packet_repackager.repackage_ffmpeg_packets`) packet-copies that stream
into `foxglove.CompressedVideo` WITHOUT re-encoding -- so `format` stays "h264". The libsvtav1/AV1
re-encode path (`VideoEncoder`, `MCAPWriter._write_video_topics` tagging `format="av01"`) only
runs for raw `sensor_msgs/Image` camera topics, which this deployment's cameras don't publish.
Note also that `data-processor`'s own `ConversionMetadata.codec_used` field is misleadingly
hardcoded to "libsvtav1" regardless of which path actually ran (see `data_processor.py`
`_convert_mcap`) -- it does NOT reflect the real per-topic codec; only the MCAP's own
`foxglove.CompressedVideo.format` field (which this reader reads) does.

The av1 codec-mapping branch itself IS exercised unconditionally, via the synthetic
`processed_episode_mcap` fixture in test_mcap_episode_reader.py (built with format="av01").
This test asserts the ground truth for real recorded data: codec == "h264".
"""

import os
from pathlib import Path

import pytest

from services.mcap_episode_reader import read_episode

EPISODE_PROCESSED_MCAP = os.environ.get("EPISODE_PROCESSED_MCAP")

pytestmark = pytest.mark.skipif(
    not EPISODE_PROCESSED_MCAP,
    reason="EPISODE_PROCESSED_MCAP env var not set; skipping real processed-bag integration test",
)


def _is_monotonic(stamps: list[int]) -> bool:
    return all(a <= b for a, b in zip(stamps, stamps[1:], strict=False))


def test_read_episode_processed_bag_joint_states_and_tau_ext_are_seven_wide() -> None:
    """measured_joint_states and external_joint_torques are preserved verbatim: 7-DOF, monotonic."""
    assert EPISODE_PROCESSED_MCAP is not None
    episode = read_episode(Path(EPISODE_PROCESSED_MCAP))

    assert episode.joint_states.stamps_ns, "joint_states has no samples"
    assert all(len(v) == 7 for v in episode.joint_states.values)
    assert _is_monotonic(episode.joint_states.stamps_ns)

    assert episode.tau_ext.stamps_ns, "tau_ext has no samples"
    assert all(len(v) == 7 for v in episode.tau_ext.values)
    assert _is_monotonic(episode.tau_ext.stamps_ns)
    # tau_ext comes from JointState.effort, which is never all-zero on a real bag (the
    # broadcaster only populates .effort; .position is always zero -- this is the bug this
    # change fixes).
    assert any(any(v != 0.0 for v in sample) for sample in episode.tau_ext.values), (
        "tau_ext is all-zero -- likely still reading .position instead of .effort"
    )

    assert episode.ext_wrench.stamps_ns, "ext_wrench has no samples"
    assert all(len(v) == 6 for v in episode.ext_wrench.values)
    assert _is_monotonic(episode.ext_wrench.stamps_ns)


def test_read_episode_processed_bag_has_three_camera_streams() -> None:
    """3 cameras present, expanded to per-frame packets: len(packets)==len(stamps)>100, monotonic
    stamps, >=1 keyframe, and byte-concat equals the original whole-stream blob (byte preservation).

    Codec is the real one (h264 -- see module docstring for why this deployment's processed bags
    are h264, not av1).
    """
    assert EPISODE_PROCESSED_MCAP is not None
    mcap_path = Path(EPISODE_PROCESSED_MCAP)
    episode = read_episode(mcap_path)

    assert set(episode.cameras) == {"wrist", "exterior_1", "exterior_2"}

    original_blobs = _read_raw_camera_blobs(mcap_path)

    for name, stream in episode.cameras.items():
        assert stream.codec == "h264", (
            f"{name}: expected h264 (packet-copied FFMPEGPacket -- see module docstring); got {stream.codec!r}"
        )
        # Per-frame expansion: real episodes have hundreds of frames, one packet each.
        assert len(stream.packets) == len(stream.stamps_ns) == len(stream.keyframe_flags) > 100, (
            f"{name} was not expanded into per-frame packets"
        )
        assert all(isinstance(p, bytes) and len(p) > 0 for p in stream.packets), f"{name} has empty packet bytes"
        assert any(stream.keyframe_flags), f"{name} has no keyframe packet"
        assert stream.keyframe_flags[0] is True, f"{name} first frame should be a keyframe"
        assert _is_monotonic(stream.stamps_ns), f"{name} stamps are not monotonic"
        assert stream.topic.endswith("/compressed_video")
        # Byte-for-byte preservation: concatenated per-frame packets reproduce the source blob.
        assert b"".join(stream.packets) == original_blobs[stream.topic], (
            f"{name} per-frame packets do not concatenate back to the original blob"
        )


def _read_raw_camera_blobs(mcap_path: Path) -> dict[str, bytes]:
    """Re-read each processed camera topic's raw whole-stream CompressedVideo blob (for the
    byte-preservation assertion), independent of the reader under test."""
    import mcap.reader
    from mcap_protobuf.decoder import DecoderFactory as ProtobufDecoderFactory

    blobs: dict[str, bytes] = {}
    with open(mcap_path, "rb") as f:
        reader = mcap.reader.make_reader(f, decoder_factories=[ProtobufDecoderFactory()])
        summary = reader.get_summary()
        assert summary is not None
        video_topics = [c.topic for c in summary.channels.values() if c.topic.endswith("/compressed_video")]
        # Restrict to the protobuf video topics so the protobuf-only decoder never meets a CDR topic.
        for _schema, channel, _message, ros_message in reader.iter_decoded_messages(topics=video_topics):
            blobs[channel.topic] = bytes(ros_message.data)
    return blobs
