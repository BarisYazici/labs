"""Unit tests for the ROS-free reversibility parser."""

from __future__ import annotations

import json

from lerobot_conversion.reversibility import FrameStamp, parse_reversibility, ros_stamp_to_ns


def test_ros_stamp_to_ns() -> None:
    assert ros_stamp_to_ns(0, 0) == 0
    assert ros_stamp_to_ns(1, 0) == 1_000_000_000
    assert ros_stamp_to_ns(0, 500) == 500
    assert ros_stamp_to_ns(1717000000, 250_000_000) == 1717000000_250_000_000


def _make_metadata(as_bytes: bool = False) -> dict:
    payload = {
        "/zed/left/image": {
            "original_topic": "/zed/left/image_raw",
            "frame_count": 3,
            "timestamp_mapping": [
                {
                    "frame_index": 2,
                    "mcap_timestamp": 1002,
                    "ros_timestamp": {"sec": 100, "nanosec": 200},
                    "frame_id": "zed_left",
                },
                {
                    "frame_index": 0,
                    "mcap_timestamp": 1000,
                    "ros_timestamp": {"sec": 100, "nanosec": 0},
                    "frame_id": "zed_left",
                },
                {
                    "frame_index": 1,
                    "mcap_timestamp": 1001,
                    "ros_timestamp": {"sec": 100, "nanosec": 100},
                    "frame_id": "zed_left",
                },
            ],
        },
        "/zed/right/image": {
            "original_topic": "/zed/right/image_raw",
            "frame_count": 2,
            "timestamp_mapping": [
                {
                    "frame_index": 1,
                    "mcap_timestamp": 2001,
                    "ros_timestamp": {"sec": 200, "nanosec": 50},
                    "frame_id": "zed_right",
                },
                {
                    "frame_index": 0,
                    "mcap_timestamp": 2000,
                    "ros_timestamp": {"sec": 200, "nanosec": 0},
                    "frame_id": "zed_right",
                },
            ],
        },
    }
    data = json.dumps(payload)
    if as_bytes:
        return {"reversibility_data": {"data": data.encode("utf-8")}}
    return {"reversibility_data": {"data": data}}


def test_parse_two_topics_ordering_and_conversion() -> None:
    result = parse_reversibility(_make_metadata())

    assert set(result) == {"/zed/left/image", "/zed/right/image"}

    left = result["/zed/left/image"]
    assert [s.frame_index for s in left] == [0, 1, 2]
    assert left == [
        FrameStamp(frame_index=0, capture_ns=ros_stamp_to_ns(100, 0), log_ns=1000, frame_id="zed_left"),
        FrameStamp(frame_index=1, capture_ns=ros_stamp_to_ns(100, 100), log_ns=1001, frame_id="zed_left"),
        FrameStamp(frame_index=2, capture_ns=ros_stamp_to_ns(100, 200), log_ns=1002, frame_id="zed_left"),
    ]

    right = result["/zed/right/image"]
    assert [s.frame_index for s in right] == [0, 1]
    assert right[0].capture_ns == ros_stamp_to_ns(200, 0)
    assert right[1].capture_ns == ros_stamp_to_ns(200, 50)
    assert right[1].log_ns == 2001


def test_parse_bytes_values() -> None:
    result = parse_reversibility(_make_metadata(as_bytes=True))
    assert result["/zed/left/image"][0].capture_ns == ros_stamp_to_ns(100, 0)


def test_missing_key_returns_empty() -> None:
    assert parse_reversibility({}) == {}
    assert parse_reversibility({"reversibility_data": None}) == {}
    assert parse_reversibility({"reversibility_data": {}}) == {}
    assert parse_reversibility({"reversibility_data": {"data": ""}}) == {}


def test_malformed_json_returns_empty() -> None:
    result = parse_reversibility({"reversibility_data": {"data": "{not valid json"}})
    assert result == {}


def test_malformed_entry_returns_empty() -> None:
    # Missing ros_timestamp on a frame -> whole parse fails safe to {}.
    bad = {
        "reversibility_data": {
            "data": json.dumps(
                {"/cam": {"timestamp_mapping": [{"frame_index": 0, "mcap_timestamp": 1}]}}
            )
        }
    }
    assert parse_reversibility(bad) == {}


def test_non_dict_payload_returns_empty() -> None:
    assert parse_reversibility({"reversibility_data": {"data": json.dumps([1, 2, 3])}}) == {}
