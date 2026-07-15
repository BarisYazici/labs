"""CLI probe for the capture-time clock-sync assumption on an MCAP file.

Reads a raw or processed MCAP, collects per-topic ``(capture_ns, log_ns)`` samples
from every header-bearing state/action topic and each camera's per-frame stamps
(via ``reversibility_data``), runs :class:`ClockSyncAnalyzer`, prints the per-topic
report, and exits non-zero on any violation. It reuses the exact same sample-building
and analyzer as the pipeline guard, so the probe verdict matches the pipeline verdict.

Usage:
    python -m lerobot_conversion.clock_sync_probe PATH.mcap [--max-latency-ms 250] \
        [--station-config config_station.yml] [--recorder-config config_data_recorder.yml]

IMPORTANT: the MCAP read path decodes ROS 2 messages and therefore imports ROS message
types (``geometry_msgs`` / ``sensor_msgs`` / ``std_msgs``). It must be run inside the ROS
container / on-station, not in the local dev env. The ``LeRobotMCAPReader`` import is done
lazily inside :func:`probe_mcap` so this module stays importable (for the pure argument
parsing) even where ROS is unavailable.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from loguru import logger

from lerobot_conversion.clock_sync_analyzer import ClockSyncAnalyzer, TopicLatencyStats
from lerobot_conversion.clock_sync_guard import build_clock_sync_samples
from lerobot_conversion.reversibility import parse_reversibility

_NS_PER_MS = 1_000_000


def probe_mcap(
    mcap_path: Path,
    max_latency_ms: float,
    station_config_path: Path | None = None,
    recorder_config_path: Path | None = None,
) -> dict[str, TopicLatencyStats]:
    """Read an MCAP, run the clock-sync analyzer, and return per-topic stats.

    Imports (and therefore requires) ROS message types via ``LeRobotMCAPReader``; run
    inside the ROS container / on-station.
    """
    # Lazy imports: these pull ROS message types and a topic-manifest YAML loader,
    # so keep them out of module scope to preserve ROS-free importability.
    from lerobot_conversion.lerobot_mcap_reader import LeRobotMCAPReader  # noqa: PLC0415
    from lerobot_conversion.topic_manifest import load_topic_manifest  # noqa: PLC0415

    topic_manifest = load_topic_manifest(station_config_path, recorder_config_path)
    reader = LeRobotMCAPReader(topic_manifest=topic_manifest)
    extracted_data = reader.extract_lerobot_data(mcap_path)

    frame_stamps_by_topic = parse_reversibility(extracted_data.metadata)
    samples = build_clock_sync_samples(
        extracted_data.robot_states,
        extracted_data.actions,
        frame_stamps_by_topic,
    )

    analyzer = ClockSyncAnalyzer(max_plausible_latency_ns=int(max_latency_ms * _NS_PER_MS))
    return analyzer.analyze(samples)


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="clock_sync_probe",
        description="Probe the capture-time clock-sync assumption on an MCAP file.",
    )
    parser.add_argument("mcap_path", type=Path, help="Path to a raw or processed MCAP file.")
    parser.add_argument(
        "--max-latency-ms",
        type=float,
        default=250.0,
        help="Plausible transport-latency ceiling in ms (default: 250).",
    )
    parser.add_argument(
        "--station-config",
        type=Path,
        default=None,
        help="Optional path to config_station.yml (improves topic classification).",
    )
    parser.add_argument(
        "--recorder-config",
        type=Path,
        default=None,
        help="Optional path to config_data_recorder.yml.",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """Run the probe and return a process exit code (0 = ok, 1 = violation/error)."""
    args = _parse_args(argv)

    if not args.mcap_path.exists():
        logger.error("MCAP file not found: {}", args.mcap_path)
        return 1

    stats = probe_mcap(
        args.mcap_path,
        args.max_latency_ms,
        station_config_path=args.station_config,
        recorder_config_path=args.recorder_config,
    )

    analyzer = ClockSyncAnalyzer(max_plausible_latency_ns=int(args.max_latency_ms * _NS_PER_MS))
    print(analyzer.render_report(stats))

    violations = [stat.topic for stat in stats.values() if not stat.ok]
    if violations:
        logger.error("Clock-sync verification FAILED for {} topic(s): {}", len(violations), violations)
        return 1

    logger.info("Clock-sync verification passed for {} topic(s).", len(stats))
    return 0


if __name__ == "__main__":
    sys.exit(main())
