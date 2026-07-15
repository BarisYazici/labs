"""ROS-free unit tests for the clock-sync guard's sample-building + decision logic."""

from __future__ import annotations

import pytest

from lerobot_conversion.clock_sync_analyzer import ClockSyncAnalyzer
from lerobot_conversion.clock_sync_guard import build_clock_sync_samples, enforce_clock_sync
from lerobot_conversion.reversibility import FrameStamp
from lerobot_conversion.temporal_synchronizer import SynchronizationError
from models.robot_action import RobotAction
from models.robot_state import RobotState

_MS = 1_000_000


def _state(timestamp_ns: int, log_time_ns: int) -> RobotState:
    return RobotState(
        timestamp_ns=timestamp_ns,
        publish_time_ns=log_time_ns,
        log_time_ns=log_time_ns,
        values=[0.0],
        names=["a"],
    )


def _action(timestamp_ns: int, log_time_ns: int) -> RobotAction:
    return RobotAction(
        timestamp_ns=timestamp_ns,
        publish_time_ns=log_time_ns,
        log_time_ns=log_time_ns,
        values=[0.0],
        names=["a"],
    )


def test_build_samples_includes_header_bearing_state_and_action() -> None:
    states = {"/joint_states": [_state(1000, 1000 + 5 * _MS), _state(2000, 2000 + 6 * _MS)]}
    actions = {"/cmd": [_action(3000, 3000 + 7 * _MS)]}

    samples = build_clock_sync_samples(states, actions, {})

    assert samples["/joint_states"] == ([1000, 2000], [1000 + 5 * _MS, 2000 + 6 * _MS])
    assert samples["/cmd"] == ([3000], [3000 + 7 * _MS])


def test_build_samples_excludes_headerless_topics() -> None:
    # Gripper Float32 / Bool: reader sets timestamp_ns == log_time_ns for every sample.
    states = {"/gripper": [_state(1000, 1000), _state(2000, 2000)]}

    samples = build_clock_sync_samples(states, {}, {})

    assert samples == {}


def test_build_samples_includes_partial_header_topic() -> None:
    # A topic is only excluded when *all* samples are headerless.
    states = {"/mixed": [_state(1000, 1000), _state(2000, 2000 + 4 * _MS)]}

    samples = build_clock_sync_samples(states, {}, {})

    assert "/mixed" in samples


def test_build_samples_skips_empty_topics() -> None:
    samples = build_clock_sync_samples({"/empty": []}, {}, {"/cam": []})
    assert samples == {}


def test_build_samples_includes_camera_frame_stamps() -> None:
    stamps = {
        "/cam/left": [
            FrameStamp(frame_index=0, capture_ns=1000, log_ns=1000 + 30 * _MS, frame_id="l"),
            FrameStamp(frame_index=1, capture_ns=2000, log_ns=2000 + 31 * _MS, frame_id="l"),
        ]
    }

    samples = build_clock_sync_samples({}, {}, stamps)

    assert samples["/cam/left"] == ([1000, 2000], [1000 + 30 * _MS, 2000 + 31 * _MS])


def test_enforce_passes_on_plausible_latency() -> None:
    samples = {"/joint_states": ([1000, 2000], [1000 + 5 * _MS, 2000 + 6 * _MS])}
    stats = enforce_clock_sync(samples, ClockSyncAnalyzer())
    assert stats["/joint_states"].ok


def test_enforce_raises_on_negative_latency() -> None:
    # Capture stamped after arrival -> different clock -> violation.
    samples = {"/joint_states": ([1000 + 10 * _MS], [1000])}
    with pytest.raises(SynchronizationError, match="Clock-sync verification failed"):
        enforce_clock_sync(samples, ClockSyncAnalyzer())


def test_enforce_raises_on_implausible_latency() -> None:
    samples = {"/cam": ([0], [500 * _MS])}  # 500 ms > 250 ms ceiling
    with pytest.raises(SynchronizationError):
        enforce_clock_sync(samples, ClockSyncAnalyzer())


def test_enforce_respects_custom_ceiling() -> None:
    samples = {"/cam": ([0], [500 * _MS])}  # 500 ms latency
    stats = enforce_clock_sync(samples, ClockSyncAnalyzer(max_plausible_latency_ns=600 * _MS))
    assert stats["/cam"].ok


def test_enforce_raises_when_expected_camera_missing() -> None:
    # /cam/left has capture stamps; /cam/right is expected but absent (reversibility
    # missing) -> would silently fall back to log-time alignment -> violation.
    samples = {"/cam/left": ([1000], [1000 + 30 * _MS])}
    with pytest.raises(SynchronizationError, match="no capture stamps"):
        enforce_clock_sync(
            samples, ClockSyncAnalyzer(), expected_topics=["/cam/left", "/cam/right"]
        )


def test_enforce_passes_when_all_expected_present() -> None:
    samples = {
        "/cam/left": ([1000], [1000 + 30 * _MS]),
        "/cam/right": ([1000], [1000 + 31 * _MS]),
    }
    stats = enforce_clock_sync(
        samples, ClockSyncAnalyzer(), expected_topics=["/cam/left", "/cam/right"]
    )
    assert stats["/cam/left"].ok and stats["/cam/right"].ok


def test_enforce_raises_on_zero_verifiable_topics() -> None:
    # No capture-stamped topics at all (e.g. reversibility absent, all state headerless):
    # nothing was confirmed, so the guard must not pass silently.
    with pytest.raises(SynchronizationError, match="no capture-stamped topics"):
        enforce_clock_sync({}, ClockSyncAnalyzer())


def test_end_to_end_build_then_enforce_raises() -> None:
    # A camera whose frames are stamped after arrival trips the guard end to end.
    states = {"/joint_states": [_state(1000, 1000 + 5 * _MS)]}
    stamps = {"/cam": [FrameStamp(frame_index=0, capture_ns=100 * _MS, log_ns=0, frame_id="c")]}

    samples = build_clock_sync_samples(states, {}, stamps)
    with pytest.raises(SynchronizationError):
        enforce_clock_sync(samples, ClockSyncAnalyzer())
