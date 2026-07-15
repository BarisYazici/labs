"""Tests for FFMPEGPacket -> H.264 CompressedVideo repackaging (packet-copy, no re-encode)."""

import io

import av
import numpy as np
import pytest

from services.ffmpeg_packet_repackager import repackage_ffmpeg_packets


def _encode_synthetic_h264(num_frames: int, width: int = 64, height: int = 48, gop: int = 1000):
    """Encode a tiny annex-b H.264 stream and return one record per encoded packet.

    Mirrors what ffmpeg_image_transport publishes: one FFMPEGPacket per frame with an
    in-band annex-b payload, a keyframe flag, and a monotonically increasing pts. We use
    a large GOP so only the first frame is a keyframe (exercises keyframe trimming).
    """
    codec = av.CodecContext.create("libx264", "w")
    codec.width = width
    codec.height = height
    codec.pix_fmt = "yuv420p"
    codec.framerate = 30
    codec.options = {"tune": "zerolatency", "preset": "ultrafast", "g": str(gop), "bf": "0"}

    raw_packets = []
    for i in range(num_frames):
        img = np.full((height, width, 3), (i * 17) % 256, dtype=np.uint8)
        frame = av.VideoFrame.from_ndarray(img, format="rgb24").reformat(format="yuv420p")
        raw_packets.extend(codec.encode(frame))
    raw_packets.extend(codec.encode(None))

    records = []
    for seq, pkt in enumerate(raw_packets):
        records.append(
            {
                "timestamp": 1_000_000 + seq * 33_000_000,  # arrival log_time ns (~30Hz)
                "publish_time": 1_000_000 + seq * 33_000_000,
                "ros_timestamp": {"sec": seq, "nanosec": 500_000_000},  # capture stamp @2Hz-ish
                "frame_id": "camera",
                "width": width,
                "height": height,
                "encoding": "libx264",
                "pts": int(pkt.pts) if pkt.pts is not None else seq,
                "flags": 1 if pkt.is_keyframe else 0,
                "is_bigendian": 0,
                "data": bytes(pkt),
            }
        )
    return records


def _decode_frame_count(video_bytes: bytes) -> list[tuple[int, int]]:
    """Decode a raw annex-b H.264 stream and return (width, height) per decoded frame."""
    container = av.open(io.BytesIO(video_bytes), format="h264")
    dims = [(f.width, f.height) for f in container.decode(video=0)]
    container.close()
    return dims


def test_repackage_produces_decodable_stream_of_all_frames():
    records = _encode_synthetic_h264(num_frames=8)
    video_bytes, metadata, frames = repackage_ffmpeg_packets(records, "/wrist/zed_node/rgb/image_rect_color/ffmpeg")

    assert video_bytes
    assert metadata["encoding"] == "h264"
    assert metadata["codec_settings"]["codec"] != "libsvtav1"  # -> MCAPWriter tags format "h264"
    assert metadata["width"] == 64
    assert metadata["height"] == 48
    assert metadata["total_frames"] == len(frames)

    decoded = _decode_frame_count(video_bytes)
    assert len(decoded) == len(frames)  # decoded frame count matches the per-frame stamps
    assert all(d == (64, 48) for d in decoded)


def test_reversibility_frames_carry_capture_stamps_in_order():
    records = _encode_synthetic_h264(num_frames=5)
    _, metadata, frames = repackage_ffmpeg_packets(records, "cam")

    # frames feed the metadata manager's reversibility record; capture stamps must be ordered.
    secs = [f["ros_timestamp"]["sec"] for f in frames]
    assert secs == sorted(secs)
    assert metadata["ros_timestamps"] == [f["ros_timestamp"] for f in frames]
    assert metadata["frame_ids"] == [f["frame_id"] for f in frames]


def test_leading_non_keyframe_packets_are_dropped():
    records = _encode_synthetic_h264(num_frames=6)
    # Simulate a recording that started mid-GOP: prepend a fake non-keyframe packet.
    assert records[0]["flags"] == 1  # first real packet is the IDR
    junk = dict(records[1])
    junk["flags"] = 0
    junk["pts"] = -1  # sorts before the keyframe
    trimmed_input = [junk, *records]

    video_bytes, metadata, frames = repackage_ffmpeg_packets(trimmed_input, "cam")
    # The junk leading packet is dropped; stream still decodes cleanly.
    assert metadata["total_frames"] == len(frames)
    decoded = _decode_frame_count(video_bytes)
    assert len(decoded) == len(frames)


def test_empty_packets_fail_loud():
    with pytest.raises(ValueError, match="No FFMPEG packets"):
        repackage_ffmpeg_packets([], "cam")


def test_duplicate_pts_after_sort_fails_loud():
    """Duplicate pts (e.g. B-frames/non-zerolatency stream) must raise, not silently reorder."""
    records = _encode_synthetic_h264(num_frames=4)
    records[2]["pts"] = records[1]["pts"]  # collapse two distinct packets onto the same pts

    with pytest.raises(ValueError, match="Non-increasing pts"):
        repackage_ffmpeg_packets(records, "cam")
