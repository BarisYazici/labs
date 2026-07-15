"""ROS-free parser for per-frame capture stamps stored in reversibility metadata.

The processed MCAP carries per-video-topic frame stamps in a ``reversibility_data``
metadata record. Each entry maps a decoded frame index to its arrival ``log_time``
(``mcap_timestamp``) and its sensor capture time (``ros_timestamp``). This module
turns that record into typed :class:`FrameStamp` lists and exposes the shared
``ros_stamp_to_ns`` helper so timestamp math stays ROS-free and unit-testable.
"""

from __future__ import annotations

import json
from dataclasses import dataclass

from loguru import logger


def ros_stamp_to_ns(sec: int, nanosec: int) -> int:
    """Convert a ROS ``builtin_interfaces/Time`` stamp to absolute nanoseconds."""
    return sec * 1_000_000_000 + nanosec


@dataclass
class FrameStamp:
    """Capture/arrival stamps for a single decoded video frame."""

    frame_index: int
    capture_ns: int  # from ros_timestamp: sec * 1e9 + nanosec
    log_ns: int  # from mcap_timestamp (arrival log_time)
    frame_id: str


def _coerce_str(value: object) -> str:
    """Decode bytes-or-str metadata values to a plain string."""
    if isinstance(value, bytes):
        return value.decode("utf-8")
    return str(value)


def parse_reversibility(metadata: dict) -> dict[str, list[FrameStamp]]:
    """Parse ``metadata["reversibility_data"]`` into per-topic frame-stamp lists.

    Returns an empty dict (and logs a warning) if the record is missing, empty, or
    malformed. Each topic's list is sorted by ``frame_index``. Robust to metadata
    values arriving as ``bytes`` or ``str``.
    """
    raw = metadata.get("reversibility_data")
    if not raw:
        logger.warning("reversibility_data missing or empty in metadata; no capture stamps available")
        return {}

    try:
        payload = raw.get("data") if isinstance(raw, dict) else None
        if not payload:
            logger.warning("reversibility_data has no 'data' payload; no capture stamps available")
            return {}
        decoded = json.loads(_coerce_str(payload))
    except (json.JSONDecodeError, UnicodeDecodeError, AttributeError, TypeError) as exc:
        logger.warning("failed to parse reversibility_data ({}); no capture stamps available", exc)
        return {}

    if not isinstance(decoded, dict):
        logger.warning("reversibility_data payload is not a topic map ({}); ignoring", type(decoded).__name__)
        return {}

    result: dict[str, list[FrameStamp]] = {}
    try:
        for topic, entry in decoded.items():
            mapping = entry.get("timestamp_mapping", []) if isinstance(entry, dict) else []
            stamps: list[FrameStamp] = []
            for item in mapping:
                ros_ts = item["ros_timestamp"]
                stamps.append(
                    FrameStamp(
                        frame_index=int(item["frame_index"]),
                        capture_ns=ros_stamp_to_ns(int(ros_ts["sec"]), int(ros_ts["nanosec"])),
                        log_ns=int(item["mcap_timestamp"]),
                        frame_id=_coerce_str(item.get("frame_id", "")),
                    )
                )
            stamps.sort(key=lambda s: s.frame_index)
            result[_coerce_str(topic)] = stamps
    except (KeyError, TypeError, ValueError) as exc:
        logger.warning("malformed reversibility_data entry ({}); no capture stamps available", exc)
        return {}

    return result
