"""Unit tests for the ROS-free ClockSyncAnalyzer."""

from __future__ import annotations

import pytest

from lerobot_conversion.clock_sync_analyzer import (
    DEFAULT_MAX_PLAUSIBLE_LATENCY_NS,
    ClockSyncAnalyzer,
    TopicLatencyStats,
)

_MS = 1_000_000


def test_shared_clock_passes() -> None:
    """A plausible positive latency (~30 ms) is a shared-clock pass."""
    analyzer = ClockSyncAnalyzer()
    capture_ns = [1_000 * _MS, 2_000 * _MS, 3_000 * _MS]
    log_ns = [1_030 * _MS, 2_035 * _MS, 3_025 * _MS]

    stats = analyzer.analyze_topic("/robot/state", capture_ns, log_ns)

    assert stats.ok is True
    assert stats.reason == ""
    assert stats.count == 3
    assert stats.median_latency_ns == 30 * _MS
    assert stats.min_latency_ns == 25 * _MS
    assert stats.max_latency_ns == 35 * _MS
    assert stats.negative_fraction == 0.0


def test_negative_latency_fails() -> None:
    """A negative median latency means capture stamped after arrival."""
    analyzer = ClockSyncAnalyzer()
    capture_ns = [1_000 * _MS, 2_000 * _MS, 3_000 * _MS]
    log_ns = [988 * _MS, 1_985 * _MS, 2_990 * _MS]  # capture is later than log

    stats = analyzer.analyze_topic("/camera/frames", capture_ns, log_ns)

    assert stats.ok is False
    assert stats.median_latency_ns < 0
    assert stats.negative_fraction == 1.0
    assert "< 0" in stats.reason
    assert "different clock" in stats.reason


def test_over_ceiling_fails() -> None:
    """A median latency above the 250 ms ceiling is implausible."""
    analyzer = ClockSyncAnalyzer()
    capture_ns = [1_000 * _MS, 2_000 * _MS]
    log_ns = [1_812 * _MS, 2_812 * _MS]  # 812 ms latency

    stats = analyzer.analyze_topic("/slow/topic", capture_ns, log_ns)

    assert stats.ok is False
    assert stats.median_latency_ns == 812 * _MS
    assert "ceiling" in stats.reason
    assert "812" in stats.reason


def test_at_ceiling_passes() -> None:
    """A median latency exactly at the ceiling is still ok (inclusive)."""
    analyzer = ClockSyncAnalyzer()
    capture_ns = [0]
    log_ns = [DEFAULT_MAX_PLAUSIBLE_LATENCY_NS]

    stats = analyzer.analyze_topic("/edge", capture_ns, log_ns)

    assert stats.ok is True
    assert stats.median_latency_ns == DEFAULT_MAX_PLAUSIBLE_LATENCY_NS


def test_zero_latency_passes() -> None:
    """A zero median latency is ok (inclusive lower bound)."""
    analyzer = ClockSyncAnalyzer()
    stats = analyzer.analyze_topic("/instant", [5 * _MS], [5 * _MS])

    assert stats.ok is True
    assert stats.median_latency_ns == 0


def test_empty_samples_not_ok() -> None:
    """Empty capture/log lists yield an explicit no-samples failure."""
    analyzer = ClockSyncAnalyzer()
    stats = analyzer.analyze_topic("/empty", [], [])

    assert stats.ok is False
    assert stats.reason == "no samples"
    assert stats.count == 0
    assert stats.median_latency_ns == 0
    assert stats.negative_fraction == 0.0


def test_mismatched_lengths_raise() -> None:
    """Mismatched capture/log lengths raise ValueError."""
    analyzer = ClockSyncAnalyzer()
    with pytest.raises(ValueError, match="Mismatched sample lengths"):
        analyzer.analyze_topic("/bad", [1, 2, 3], [1, 2])


def test_custom_threshold() -> None:
    """A custom (looser) threshold flips an otherwise-failing verdict."""
    capture_ns = [0]
    log_ns = [500 * _MS]  # 500 ms latency

    strict = ClockSyncAnalyzer()
    assert strict.analyze_topic("/t", capture_ns, log_ns).ok is False

    loose = ClockSyncAnalyzer(max_plausible_latency_ns=1_000 * _MS)
    loose_stats = loose.analyze_topic("/t", capture_ns, log_ns)
    assert loose_stats.ok is True
    assert loose_stats.reason == ""


def test_negative_fraction_partial() -> None:
    """negative_fraction reflects the share of negative-latency samples."""
    analyzer = ClockSyncAnalyzer()
    capture_ns = [0, 0, 0, 0]
    log_ns = [-10, 20 * _MS, 30 * _MS, 40 * _MS]  # 1 of 4 negative

    stats = analyzer.analyze_topic("/mixed", capture_ns, log_ns)

    assert stats.negative_fraction == 0.25
    assert stats.ok is True  # median is still positive


def test_analyze_multiple_topics_preserves_order() -> None:
    """analyze() returns one entry per input topic, in input order."""
    analyzer = ClockSyncAnalyzer()
    samples: dict[str, tuple[list[int], list[int]]] = {
        "/a": ([0], [10 * _MS]),
        "/b": ([0], [-5 * _MS]),
        "/c": ([], []),
    }

    result = analyzer.analyze(samples)

    assert list(result.keys()) == ["/a", "/b", "/c"]
    assert result["/a"].ok is True
    assert result["/b"].ok is False
    assert result["/c"].reason == "no samples"
    assert all(isinstance(stat, TopicLatencyStats) for stat in result.values())


def test_render_report_smoke() -> None:
    """render_report produces an aligned table with headers and verdicts."""
    analyzer = ClockSyncAnalyzer()
    samples: dict[str, tuple[list[int], list[int]]] = {
        "/robot/state": ([0], [30 * _MS]),
        "/camera/frames": ([0], [-12 * _MS]),
    }

    report = analyzer.render_report(analyzer.analyze(samples))
    lines = report.splitlines()

    header = lines[0]
    for column in ("topic", "n", "median ms", "min ms", "max ms", "%neg", "status", "reason"):
        assert column in header

    assert "OK" in report
    assert "FAIL" in report
    assert "/robot/state" in report
    assert "/camera/frames" in report
    # Every data row must be padded to the same width for alignment.
    data_lines = [line for line in lines if "|" in line]
    assert len({len(line) for line in data_lines}) == 1


def test_render_report_empty() -> None:
    """render_report on no topics still renders the header row."""
    analyzer = ClockSyncAnalyzer()
    report = analyzer.render_report({})
    assert "topic" in report
    assert "status" in report
