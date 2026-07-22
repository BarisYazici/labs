"""Tests for the byte-preserving H.264 Annex-B access-unit splitter.

The load-bearing property is byte-for-byte preservation: concatenating every split access unit
must reproduce the original encoded blob exactly, because the reader is a raw extraction layer,
not a transcoder. These run against a REAL libx264-encoded multi-frame stream (via
`conftest.encode_h264_annexb`), not a hand-forged NAL blob.
"""

from conftest import NUM_VIDEO_FRAMES, encode_h264_annexb

from services.h264_annexb import split_annexb_access_units


def test_split_reproduces_blob_byte_for_byte() -> None:
    """Concatenating all access units must equal the original blob exactly."""
    blob, _ = encode_h264_annexb()
    frames = split_annexb_access_units(blob)
    assert b"".join(packet for packet, _ in frames) == blob


def test_split_count_matches_encoded_frame_count() -> None:
    """One access unit per encoded frame (B-frames disabled, so packets == input frames)."""
    blob, encoded_packet_count = encode_h264_annexb()
    frames = split_annexb_access_units(blob)
    assert len(frames) == encoded_packet_count == NUM_VIDEO_FRAMES


def test_first_frame_is_keyframe_and_multiple_keyframes_present() -> None:
    """The stream starts on an IDR, and spanning >1 GOP yields more than one keyframe."""
    blob, _ = encode_h264_annexb()
    frames = split_annexb_access_units(blob)
    keyframe_flags = [is_keyframe for _, is_keyframe in frames]
    assert keyframe_flags[0] is True
    assert sum(keyframe_flags) >= 2
    # Every packet has real bytes and begins with an Annex-B start code.
    for packet, _ in frames:
        assert len(packet) > 0
        assert packet[:4] == b"\x00\x00\x00\x01" or packet[:3] == b"\x00\x00\x01"


def test_empty_blob_yields_no_frames() -> None:
    """No NAL start codes -> no access units (defensive, not a real recorded case)."""
    assert split_annexb_access_units(b"") == []
    assert split_annexb_access_units(b"\x00\x00\x00\x00") == []
