"""ROS-free clock-sync guard: build latency samples and enforce the verdict.

This module holds the *pure* part of the fail-loud clock-sync guard so it can be
unit-tested without ROS (and reused by both the pipeline converter and the
on-station probe CLI). It builds the ``{topic: (capture_ns, log_ns)}`` samples
dict from already-extracted robot state/action objects and per-camera frame
stamps, then runs :class:`ClockSyncAnalyzer` and raises on any violation.

Headerless topics (gripper ``Float32`` / ``Bool``) carry no capture stamp -- the
reader sets ``timestamp_ns == log_time_ns`` for them -- so they cannot inform a
clock-sync verdict and are excluded from the samples.
"""

from __future__ import annotations

from typing import Protocol

from loguru import logger

from lerobot_conversion.clock_sync_analyzer import ClockSyncAnalyzer, TopicLatencyStats
from lerobot_conversion.reversibility import FrameStamp
from lerobot_conversion.temporal_synchronizer import SynchronizationError


class _HasStamps(Protocol):
    """Structural type for a state/action sample carrying capture + arrival time."""

    timestamp_ns: int  # capture time (header.stamp) when available
    log_time_ns: int  # bag arrival time (message.log_time)


def build_clock_sync_samples(
    robot_states: dict[str, list[_HasStamps]],
    actions: dict[str, list[_HasStamps]],
    frame_stamps_by_topic: dict[str, list[FrameStamp]],
) -> dict[str, tuple[list[int], list[int]]]:
    """Build the ``{topic: (capture_ns, log_ns)}`` samples dict for the guard.

    Header-bearing state and action topics contribute ``capture_ns=[s.timestamp_ns]``
    and ``log_ns=[s.log_time_ns]``. Headerless topics -- where every sample has
    ``timestamp_ns == log_time_ns`` -- are excluded, as they have no independent
    capture stamp to verify. Each camera contributes its per-frame capture/arrival
    stamps from ``frame_stamps_by_topic``. Empty topics are skipped.
    """
    samples: dict[str, tuple[list[int], list[int]]] = {}

    for topic, entries in {**robot_states, **actions}.items():
        if not entries:
            continue
        if all(entry.timestamp_ns == entry.log_time_ns for entry in entries):
            # Headerless topic (gripper Float32 / Bool): no capture stamp to verify.
            logger.debug("clock-sync guard: skipping headerless topic {} (no capture stamp)", topic)
            continue
        capture_ns = [entry.timestamp_ns for entry in entries]
        log_ns = [entry.log_time_ns for entry in entries]
        samples[topic] = (capture_ns, log_ns)

    for topic, stamps in frame_stamps_by_topic.items():
        if not stamps:
            continue
        capture_ns = [stamp.capture_ns for stamp in stamps]
        log_ns = [stamp.log_ns for stamp in stamps]
        samples[topic] = (capture_ns, log_ns)

    return samples


def enforce_clock_sync(
    samples: dict[str, tuple[list[int], list[int]]],
    analyzer: ClockSyncAnalyzer,
    expected_topics: list[str] | None = None,
) -> dict[str, TopicLatencyStats]:
    """Run the analyzer over ``samples`` and fail loud on any clock-sync violation.

    Returns the per-topic stats on success (also logging the report at INFO). On any
    ``!ok`` topic, logs the report at ERROR and raises :class:`SynchronizationError`
    so the caller aborts before writing a silently-misaligned dataset.

    ``expected_topics`` (e.g. the camera topics from ``compressed_videos``) that are
    absent from ``samples`` are treated as violations too: a missing topic means it had
    no capture stamps (reversibility metadata absent), so it would fall back to
    log-time alignment *un-verified* -- exactly the silent skew this guard prevents.
    A guard that verifies zero topics is itself a violation (nothing was confirmed).
    """
    stats = analyzer.analyze(samples)
    report = analyzer.render_report(stats)

    violations = [stat.topic for stat in stats.values() if not stat.ok]

    missing = sorted(set(expected_topics or []) - set(samples))
    if missing:
        logger.error(
            "Clock-sync verification FAILED: expected topic(s) had no capture stamps "
            "(reversibility metadata absent -> would silently use log-time): {}",
            missing,
        )

    if not stats and not missing:
        # No verifiable capture-stamped topics at all: we cannot confirm alignment.
        raise SynchronizationError(
            "Clock-sync verification found no capture-stamped topics to verify; "
            "cannot confirm publishers share a clock. Refusing to build a dataset "
            "that would fall back to log-time alignment un-verified."
        )

    if violations or missing:
        raise SynchronizationError(
            f"Clock-sync verification failed. Skewed topic(s): {violations}. "
            f"Un-verifiable (no capture stamps) topic(s): {missing}. "
            "Publishers are not on a shared clock (or reversibility is missing); "
            "refusing to build a misaligned dataset."
        )

    logger.info("Clock-sync verification passed:\n{}", report)
    return stats
