"""ROS-free parser for the per-frame capture stamps in ``reversibility_data``.

Copy-adapted (deliberately, not imported) from
``services/pipeline/dataset-builder/src/lerobot_conversion/reversibility.py`` --
episode-viz is a separate deployable, so we duplicate the minimal parsing rather
than couple the two services. This trimmed version returns only the per-topic
*capture* stamps (nanoseconds, ``header.stamp`` basis) that episode-viz needs; the
original also carries ``log_time``/``frame_id`` for clock-sync analysis we don't do
here.

The processed MCAP carries this record as an MCAP *metadata* record named
``reversibility_data`` whose single ``data`` field is the JSON produced by
data-processor's ``metadata_manager._generate_reversibility_data`` /
``mcap_writer._write_metadata`` -- a per-video-topic map of
``{original_topic, frame_count, timestamp_mapping: [{frame_index, mcap_timestamp,
ros_timestamp: {sec, nanosec}, frame_id}, ...]}``.
"""

import json


def _ros_stamp_to_ns(sec: int, nanosec: int) -> int:
    """Convert a ROS ``builtin_interfaces/Time`` stamp to absolute nanoseconds."""
    return sec * 1_000_000_000 + nanosec


def _coerce_str(value: object) -> str:
    """Decode bytes-or-str metadata values to a plain string."""
    if isinstance(value, bytes):
        return value.decode("utf-8")
    return str(value)


def parse_reversibility_capture_ns(metadata: dict) -> dict[str, list[int]]:
    """Parse ``metadata["reversibility_data"]`` into per-topic capture-stamp lists.

    Args:
        metadata: ``{record_name: {field: value}}`` as built from
            ``McapReader.iter_metadata()`` (``metadata[name] = dict(record.metadata)``).

    Returns:
        ``{video_topic: [capture_ns, ...]}`` with each list ordered by
        ``frame_index``. Returns ``{}`` if the record is missing/empty/malformed --
        the *reader* decides whether an absent stamp list for a real camera topic is
        a hard error (it is), keeping this parser a pure, total function.
    """
    raw = metadata.get("reversibility_data")
    if not raw:
        return {}

    try:
        payload = raw.get("data") if isinstance(raw, dict) else None
        if not payload:
            return {}
        decoded = json.loads(_coerce_str(payload))
    except (json.JSONDecodeError, UnicodeDecodeError, AttributeError, TypeError):
        return {}

    if not isinstance(decoded, dict):
        return {}

    result: dict[str, list[int]] = {}
    try:
        for topic, entry in decoded.items():
            mapping = entry.get("timestamp_mapping", []) if isinstance(entry, dict) else []
            frames = sorted(mapping, key=lambda item: int(item["frame_index"]))
            stamps: list[int] = []
            for item in frames:
                ros_ts = item["ros_timestamp"]
                stamps.append(_ros_stamp_to_ns(int(ros_ts["sec"]), int(ros_ts["nanosec"])))
            result[_coerce_str(topic)] = stamps
    except (KeyError, TypeError, ValueError):
        return {}

    return result
