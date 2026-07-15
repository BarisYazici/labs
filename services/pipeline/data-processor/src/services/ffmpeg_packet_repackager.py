"""Repackage recorded ``ffmpeg_image_transport_msgs/FFMPEGPacket`` streams.

The fr3_station recorder captures the ZED wrapper's already-H.264-encoded
``.../image_rect_color/ffmpeg`` topic (FFMPEGPacket) instead of raw
``sensor_msgs/Image``. Each packet is one encoded frame in annex-b form, so the
whole stream is reconstructed by concatenating the packet payloads in decode
order -- there is NO re-encode here (unlike :class:`VideoEncoder`). The result is
a plain H.264 elementary stream that goes into the same ``foxglove.CompressedVideo``
message the downstream dataset-builder already decodes.

Two correctness rules make the packet-copy exact:

* **Decode order == capture order.** The ZED ffmpeg publisher must run with
  ``tune: zerolatency`` (no B-frames, no lookahead), so ``pts`` order equals both
  decode order and capture order. We sort by ``pts`` and pair every frame with its
  ``header.stamp`` capture time -- the capture-time alignment the reader relies on.
* **Start on a keyframe.** A recording can begin mid-GOP, so the leading packets
  may reference frames that were never recorded and would decode to garbage. We
  drop every packet before the first keyframe (``AV_PKT_FLAG_KEY``) so the stream
  begins with a self-contained IDR and the decoded-frame count matches the
  per-frame stamps.
"""

from __future__ import annotations

from itertools import pairwise
from typing import Any

import numpy as np
from loguru import logger

# AV_PKT_FLAG_KEY: ffmpeg_image_transport copies the AVPacket flags verbatim, so
# bit 0 marks a keyframe (IDR) packet.
AV_PKT_FLAG_KEY = 0x0001

MIN_FRAMES_FOR_FRAME_RATE = 2
DEFAULT_FRAME_RATE = 30.0


def _capture_ns(packet: dict[str, Any]) -> int:
    ros_ts = packet["ros_timestamp"]
    return int(ros_ts["sec"]) * 1_000_000_000 + int(ros_ts["nanosec"])


def _calculate_frame_rate(packets: list[dict[str, Any]]) -> float:
    """Median-interval frame rate from per-frame capture stamps (robust to outliers)."""
    if len(packets) < MIN_FRAMES_FOR_FRAME_RATE:
        return DEFAULT_FRAME_RATE

    capture_times = [_capture_ns(p) for p in packets]
    intervals = [b - a for a, b in pairwise(capture_times) if b - a > 0]
    if not intervals:
        return DEFAULT_FRAME_RATE

    frame_rate = 1_000_000_000 / float(np.median(intervals))
    return max(1.0, min(120.0, frame_rate))


def _trim_to_first_keyframe(packets: list[dict[str, Any]], topic: str) -> list[dict[str, Any]]:
    """Drop leading packets until the first keyframe so the stream is decodable from the start.

    If no packet carries the keyframe flag (some encoders/plugins may not set it),
    keep every packet and warn rather than discarding the whole episode.
    """
    for index, packet in enumerate(packets):
        if int(packet.get("flags", 0)) & AV_PKT_FLAG_KEY:
            if index:
                logger.warning(
                    "Dropping {} leading non-keyframe packet(s) on {} so the H.264 stream starts on an IDR",
                    index,
                    topic,
                )
            return packets[index:]

    logger.warning(
        "No keyframe flag found on {} ({} packets); keeping all packets -- decode may drop leading frames",
        topic,
        len(packets),
    )
    return packets


def repackage_ffmpeg_packets(
    packets: list[dict[str, Any]], topic: str
) -> tuple[bytes, dict[str, Any], list[dict[str, Any]]]:
    """Concatenate FFMPEGPacket payloads into one H.264 stream (no re-encode).

    Args:
        packets: FFMPEGPacket records for a single topic. Each dict carries
            ``timestamp`` (arrival log_time ns), ``publish_time``, ``ros_timestamp``
            (``{sec, nanosec}`` capture stamp), ``frame_id``, ``width``, ``height``,
            ``pts``, ``flags``, ``encoding`` and ``data`` (annex-b bytes).
        topic: source topic name, for logging.

    Returns:
        ``(video_bytes, metadata, frames)`` where ``metadata`` mirrors
        :meth:`VideoEncoder.encode_frames`' second return value and ``frames`` is the
        kept, ordered per-frame list to feed the metadata manager (reversibility).
    """
    if not packets:
        raise ValueError(f"No FFMPEG packets provided for repackaging topic {topic}")

    ordered = sorted(packets, key=lambda p: (int(p["pts"]), int(p["timestamp"])))
    for prev, curr in pairwise(ordered):
        if int(curr["pts"]) <= int(prev["pts"]):
            raise ValueError(
                f"Non-increasing pts after sort for topic {topic} ({prev['pts']} -> {curr['pts']}); "
                "sorting by (pts, timestamp) assumes a zerolatency, no-B-frame encode where pts order "
                "equals decode order. Duplicate/out-of-order pts means the stream has B-frames or was "
                "reordered, and packet-copy repackaging would emit corrupt video."
            )
    kept = _trim_to_first_keyframe(ordered, topic)
    if not kept:
        raise ValueError(f"No decodable FFMPEG packets remain for topic {topic} after keyframe trim")

    video_bytes = b"".join(bytes(p["data"]) for p in kept)
    if not video_bytes:
        raise ValueError(f"Repackaged H.264 stream for {topic} is empty")

    first = kept[0]
    width = int(first["width"])
    height = int(first["height"])
    frame_rate = _calculate_frame_rate(kept)

    # frames feed the metadata manager (image properties + per-frame reversibility);
    # step/is_bigendian are irrelevant for an encoded stream but the schema expects them.
    frames: list[dict[str, Any]] = []
    for packet in kept:
        frame = dict(packet)
        frame.setdefault("step", 0)
        frame.setdefault("is_bigendian", int(packet.get("is_bigendian", 0)))
        frame["encoding"] = "h264"
        frames.append(frame)

    timestamps = [int(p["timestamp"]) for p in kept]
    metadata: dict[str, Any] = {
        "total_frames": len(kept),
        "width": width,
        "height": height,
        "frame_rate": frame_rate,
        "encoding": "h264",
        # codec != libsvtav1 -> MCAPWriter tags the CompressedVideo format as "h264".
        "codec_settings": {"codec": "libx264", "gop_size": None, "frame_rate": frame_rate},
        "timestamps": timestamps,
        "ros_timestamps": [p["ros_timestamp"] for p in kept],
        "frame_ids": [p["frame_id"] for p in kept],
        "duration_ms": (timestamps[-1] - timestamps[0]) / 1_000_000,
        "original_properties": {"encoding": "h264", "step": 0, "is_bigendian": int(first.get("is_bigendian", 0))},
    }

    logger.info(
        "Repackaged {} FFMPEG packets from {} into {} bytes of H.264 ({}x{} @ {:.2f} FPS)",
        len(kept),
        topic,
        len(video_bytes),
        width,
        height,
        frame_rate,
    )
    return video_bytes, metadata, frames
