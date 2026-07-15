"""Unit tests for the ROS-free frame/stamp pairing helper.

Full video decoding needs a real MCAP/video and runs only in the ROS container /
on-station. The pure pairing logic (position-based zip with mismatch handling) is
factored out so it can be exercised without ffmpeg or ROS message types.
"""

from __future__ import annotations

from pathlib import Path

from lerobot_conversion.reversibility import FrameStamp
from lerobot_conversion.video_frame_extractor import pair_frames_with_stamps


def _stamp(i: int) -> FrameStamp:
    return FrameStamp(frame_index=i, capture_ns=1000 + i, log_ns=2000 + i, frame_id="cam")


def test_pair_equal_lengths() -> None:
    paths = [Path(f"frame_{i:06d}.png") for i in range(3)]
    stamps = [_stamp(i) for i in range(3)]

    pairs = pair_frames_with_stamps(paths, stamps)

    assert len(pairs) == 3
    assert [p.frame_index for _, p in pairs] == [0, 1, 2]
    assert [path for path, _ in pairs] == paths


def test_pair_by_position() -> None:
    paths = [Path("a.png"), Path("b.png")]
    stamps = [_stamp(0), _stamp(1)]

    pairs = pair_frames_with_stamps(paths, stamps)

    assert pairs[0] == (Path("a.png"), stamps[0])
    assert pairs[1] == (Path("b.png"), stamps[1])


def test_more_frames_than_stamps_truncates_to_stamps() -> None:
    paths = [Path(f"f{i}.png") for i in range(5)]
    stamps = [_stamp(i) for i in range(3)]

    pairs = pair_frames_with_stamps(paths, stamps)

    assert len(pairs) == 3
    assert [path for path, _ in pairs] == paths[:3]


def test_more_stamps_than_frames_truncates_to_frames() -> None:
    paths = [Path("f0.png"), Path("f1.png")]
    stamps = [_stamp(i) for i in range(5)]

    pairs = pair_frames_with_stamps(paths, stamps)

    assert len(pairs) == 2
    assert [p.frame_index for _, p in pairs] == [0, 1]


def test_empty_inputs() -> None:
    assert pair_frames_with_stamps([], []) == []
    assert pair_frames_with_stamps([Path("f.png")], []) == []
    assert pair_frames_with_stamps([], [_stamp(0)]) == []


def test_no_silent_padding() -> None:
    # A mismatch must shorten, never invent (path, stamp) pairs.
    paths = [Path("only.png")]
    stamps = [_stamp(0), _stamp(1), _stamp(2)]

    pairs = pair_frames_with_stamps(paths, stamps)

    assert len(pairs) == 1
