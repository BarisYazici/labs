"""ROS-free clock-sync analysis for capture-time alignment.

Given per-topic samples of ``(capture_ns, log_ns)``, compute transport latency
``latency = log_ns - capture_ns`` and per-topic statistics, then verify the
clock-sync assumption: every publisher must share a clock, so the median
transport latency must be non-negative and below a plausible ceiling. A negative
median (capture stamped *after* arrival) or an implausibly large gap means the
publisher is on a different clock, which invalidates capture-time alignment.

This module is deliberately dependency-light (pure Python, no numpy, no ROS) so
it can be unit-tested locally and reused by both the pipeline guard and the
on-station probe.
"""

from __future__ import annotations

import statistics
from dataclasses import dataclass

DEFAULT_MAX_PLAUSIBLE_LATENCY_NS = 250_000_000  # 250 ms

_NS_PER_MS = 1_000_000


@dataclass(frozen=True)
class TopicLatencyStats:
    """Per-topic transport-latency statistics and clock-sync verdict."""

    topic: str
    count: int
    median_latency_ns: int
    min_latency_ns: int
    max_latency_ns: int
    negative_fraction: float
    ok: bool
    reason: str  # "" if ok, else why it failed


class ClockSyncAnalyzer:
    """Verify that publishers share a clock via transport-latency statistics."""

    def __init__(self, max_plausible_latency_ns: int = DEFAULT_MAX_PLAUSIBLE_LATENCY_NS) -> None:
        """Store the plausible-latency ceiling used for the clock-sync verdict."""
        self.max_plausible_latency_ns = max_plausible_latency_ns

    def analyze_topic(self, topic: str, capture_ns: list[int], log_ns: list[int]) -> TopicLatencyStats:
        """Compute latency stats and the clock-sync verdict for a single topic.

        ``latency = log_ns - capture_ns``. The topic is ``ok`` iff it has samples
        and ``0 <= median_latency_ns <= max_plausible_latency_ns``.
        """
        if len(capture_ns) != len(log_ns):
            raise ValueError(
                f"Mismatched sample lengths for topic {topic!r}: "
                f"{len(capture_ns)} capture_ns vs {len(log_ns)} log_ns"
            )

        if not capture_ns:
            return TopicLatencyStats(
                topic=topic,
                count=0,
                median_latency_ns=0,
                min_latency_ns=0,
                max_latency_ns=0,
                negative_fraction=0.0,
                ok=False,
                reason="no samples",
            )

        latencies = [log - capture for capture, log in zip(capture_ns, log_ns, strict=True)]
        median_latency_ns = int(statistics.median(latencies))
        min_latency_ns = min(latencies)
        max_latency_ns = max(latencies)
        negative_count = sum(1 for latency in latencies if latency < 0)
        negative_fraction = negative_count / len(latencies)

        ok, reason = self._verdict(median_latency_ns)

        return TopicLatencyStats(
            topic=topic,
            count=len(latencies),
            median_latency_ns=median_latency_ns,
            min_latency_ns=min_latency_ns,
            max_latency_ns=max_latency_ns,
            negative_fraction=negative_fraction,
            ok=ok,
            reason=reason,
        )

    def analyze(self, samples: dict[str, tuple[list[int], list[int]]]) -> dict[str, TopicLatencyStats]:
        """Analyze many topics, preserving input order."""
        return {
            topic: self.analyze_topic(topic, capture_ns, log_ns)
            for topic, (capture_ns, log_ns) in samples.items()
        }

    def _verdict(self, median_latency_ns: int) -> tuple[bool, str]:
        if median_latency_ns < 0:
            return False, (
                f"median latency {_ns_to_ms(median_latency_ns)}ms < 0: "
                "capture stamped after arrival — different clock"
            )
        if median_latency_ns > self.max_plausible_latency_ns:
            return False, (
                f"median latency {_ns_to_ms(median_latency_ns)}ms > "
                f"{_ns_to_ms(self.max_plausible_latency_ns)}ms ceiling"
            )
        return True, ""

    def render_report(self, stats: dict[str, TopicLatencyStats]) -> str:
        """Render an aligned, human-readable text table of the per-topic verdicts."""
        headers = ("topic", "n", "median ms", "min ms", "max ms", "%neg", "status", "reason")
        rows: list[tuple[str, ...]] = [headers]

        for stat in stats.values():
            rows.append(
                (
                    stat.topic,
                    str(stat.count),
                    _ns_to_ms(stat.median_latency_ns),
                    _ns_to_ms(stat.min_latency_ns),
                    _ns_to_ms(stat.max_latency_ns),
                    f"{stat.negative_fraction * 100:.1f}",
                    "OK" if stat.ok else "FAIL",
                    stat.reason,
                )
            )

        widths = [max(len(row[column]) for row in rows) for column in range(len(headers))]
        lines = [_format_row(row, widths) for row in rows]
        separator = "-+-".join("-" * width for width in widths)
        lines.insert(1, separator)
        return "\n".join(lines)


def _ns_to_ms(value_ns: int) -> str:
    """Format nanoseconds as a millisecond string with one decimal place."""
    return f"{value_ns / _NS_PER_MS:.1f}"


def _format_row(row: tuple[str, ...], widths: list[int]) -> str:
    return " | ".join(cell.ljust(width) for cell, width in zip(row, widths, strict=True))
