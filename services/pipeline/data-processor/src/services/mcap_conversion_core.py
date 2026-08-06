"""Shared stage-1 MCAP -> CompressedVideo conversion core.

Both entry points for the raw->processed conversion step share this module:

* :class:`services.data_processor.DataProcessor` (the always-on daemon; auto-discovers
  every camera topic in the MCAP).
* :class:`scripts.mcap_converter.MCAPConverter` (the standalone CLI, used when the
  data-processor service image is unavailable; converts only the caller-provided
  ``camera_topics``).

Before this module existed the two call sites carried independently-drifted copies of this
logic, and the CLI script lacked the FFMPEGPacket (pre-encoded H.264) path entirely. Callers
own construction and cleanup of the ``MCAPReader``/``VideoEncoder``/``MetadataManager``/
``MCAPWriter`` instances (via their own module-level imports, so unit tests can keep
monkeypatching each caller's names) and pass the constructed instances in here.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from loguru import logger

from services.ffmpeg_packet_repackager import repackage_ffmpeg_packets
from services.mcap_reader import MCAPReader
from services.mcap_writer import MCAPWriter
from services.metadata_manager import MetadataManager
from services.video_encoder import VideoEncoder

# Image-topic suffixes mapped to "compressed_video" by generate_output_topic_name.
# Also duplicated (by necessity -- separate package, no shared import path) in
# dataset-builder/src/lerobot_conversion/topic_manifest.py::_to_processed_video_topic;
# keep both lists in sync by hand if this one changes.
IMAGE_TOPIC_SUFFIXES: tuple[str, ...] = ("image_raw", "image_rect_raw", "image_rect_color")


def generate_output_topic_name(input_topic: str) -> str:
    """Generate output topic name by replacing an image suffix with 'compressed_video'.

    FFMPEGPacket topics are the image topic with a trailing image_transport suffix
    (e.g. .../image_rect_color/ffmpeg); strip it so both raw and ffmpeg inputs map to the
    same processed .../compressed_video topic the dataset-builder expects.

    Examples:
        /frame_camera/D455/color/image_raw -> /frame_camera/D455/color/compressed_video
        /zed/zed_node/left/image_rect_color/ffmpeg -> /zed/zed_node/left/compressed_video

    Args:
        input_topic: Original image (or FFMPEGPacket) topic name.

    Returns:
        Output topic name for compressed video.
    """
    base_topic = input_topic[: -len("/ffmpeg")] if input_topic.endswith("/ffmpeg") else input_topic

    for suffix in IMAGE_TOPIC_SUFFIXES:
        if base_topic.endswith(suffix):
            return base_topic[: -len(suffix)] + "compressed_video"

    # Fallback: append compressed_video
    return base_topic + "/compressed_video"


@dataclass
class MCAPConversionResult:
    """Everything a caller needs to build its own return type / do its own validation."""

    converted_video_data: dict[str, dict[str, Any]]
    image_data: dict[str, list[dict[str, Any]]]
    non_image_data: dict[str, list[dict[str, Any]]]
    original_metadata: dict[str, Any]
    used_topics: list[str] = field(default_factory=list)
    total_frame_count: int = 0


def convert_mcap(  # noqa: C901, PLR0913
    mcap_reader: MCAPReader,
    video_encoder: VideoEncoder,
    metadata_manager: MetadataManager,
    mcap_writer: MCAPWriter,
    input_mcap: Path,
    conversion_config: dict[str, Any],
    *,
    camera_topics: list[str] | None = None,
    episode_context: dict[str, Any] | None = None,
    allow_no_cameras: bool = False,
) -> MCAPConversionResult:
    """Run the shared stage-1 conversion against already-constructed service instances.

    Discovers camera topics from ``input_mcap`` (both raw ``sensor_msgs/Image`` and
    pre-encoded ``FFMPEGPacket`` topics). When ``camera_topics`` is given, conversion is
    restricted to that subset -- a requested topic absent from the MCAP is only warned
    about, never fatal, matching the CLI script's original explicit-topic-list behavior.
    When omitted, every discovered topic of either kind is converted, matching the
    service's auto-discovery behavior.

    Args:
        mcap_reader: Constructed MCAPReader for ``input_mcap``.
        video_encoder: Constructed VideoEncoder for the raw-Image re-encode path.
        metadata_manager: Constructed MetadataManager for reversibility metadata.
        mcap_writer: Constructed MCAPWriter for the output MCAP.
        input_mcap: Input MCAP file path (used for error messages only).
        conversion_config: Passed through verbatim to
            ``metadata_manager.generate_metadata`` (e.g. ``{"codec_settings": ...}``).
        camera_topics: Optional whitelist restricting which discovered topics are
            converted. ``None`` converts every discovered topic.
        episode_context: Optional episode/task provenance metadata to embed.
        allow_no_cameras: When True, a MCAP with no camera topics of either kind converts
            as a valid, completable camera-less episode instead of raising. Set for
            deployments with no cameras (e.g. fr3_mobile_duo).

    Returns:
        MCAPConversionResult with the converted video data and bookkeeping needed by
        callers to build their own metadata/return types.

    Raises:
        ValueError: No camera topics of either kind were found in the MCAP and
            ``allow_no_cameras`` is False.
    """
    original_metadata: dict[str, Any] = mcap_reader.read_original_metadata()

    discovered_image_topics = mcap_reader.discover_image_topics()
    ffmpeg_topics = mcap_reader.discover_ffmpeg_topics()

    if camera_topics is not None:
        requested = set(camera_topics)
        discovered_image_topics = [topic for topic in discovered_image_topics if topic in requested]
        ffmpeg_topics = [topic for topic in ffmpeg_topics if topic in requested]
        found = set(discovered_image_topics) | set(ffmpeg_topics)
        for topic in camera_topics:
            if topic not in found:
                logger.warning(f"Camera topic not found in MCAP: {topic}")

    if ffmpeg_topics:
        logger.info("Discovered FFMPEG (H.264) camera topics from MCAP: {}", ffmpeg_topics)
    if discovered_image_topics:
        logger.info("Discovered raw Image camera topics from MCAP: {}", discovered_image_topics)
    if not ffmpeg_topics and not discovered_image_topics:
        if not allow_no_cameras:
            # Zero camera topics of either kind means a silent-camera bag: fail loudly so
            # the caller can mark the episode ERROR (and, for the service, retain the raw copy).
            raise ValueError(
                f"No camera topics discovered in MCAP {input_mcap} "
                "(neither FFMPEGPacket nor sensor_msgs/Image topics found)"
            )
        # Camera-less rig (e.g. fr3_mobile_duo): an episode with no video streams is a
        # valid, completable episode whose exported dataset has no observation.image* keys.
        logger.info("No camera topics in {}; converting a camera-less episode", input_mcap)

    # Read raw Image frames (excluding ffmpeg topics, which are repackaged separately
    # and must not be preserved verbatim in the processed MCAP).
    image_data, non_image_data = mcap_reader.read_messages(discovered_image_topics, exclude_topics=ffmpeg_topics)
    packet_data = mcap_reader.read_ffmpeg_packets(ffmpeg_topics)

    converted_video_data: dict[str, dict[str, Any]] = {}
    total_frame_count = 0

    # Raw Image topics: decode + re-encode (legacy path).
    used_topics: list[str] = list(discovered_image_topics)
    for topic in used_topics:
        frames: list[dict[str, Any]] = image_data.get(topic, [])
        if not frames:
            # No frames captured for this topic — skip encoding but keep processing others.
            logger.warning("No frames provided for topic {}, skipping encoding", topic)
            continue

        logger.info("Converting camera topic: {}", topic)
        total_frame_count += len(frames)

        video_data, encoding_metadata = video_encoder.encode_frames(frames, topic)

        output_topic: str = generate_output_topic_name(topic)
        converted_video_data[output_topic] = {
            "video_data": video_data,
            "metadata": encoding_metadata,
            "original_topic": topic,
        }

        logger.info("Converted {} frames: {} -> {}", len(frames), topic, output_topic)

    # FFMPEGPacket topics: packet-copy repackage into H.264 CompressedVideo (no re-encode).
    for topic in ffmpeg_topics:
        packets = packet_data.get(topic) or []
        if not packets:
            logger.warning("No FFMPEG packets for topic {}, skipping", topic)
            continue

        logger.info("Repackaging FFMPEG camera topic: {}", topic)
        video_data, encoding_metadata, kept_frames = repackage_ffmpeg_packets(packets, topic)
        total_frame_count += len(kept_frames)

        # Feed the kept (trimmed) per-frame list to the metadata manager so the
        # reversibility capture stamps match the concatenated stream exactly.
        image_data[topic] = kept_frames
        used_topics.append(topic)

        output_topic = generate_output_topic_name(topic)
        converted_video_data[output_topic] = {
            "video_data": video_data,
            "metadata": encoding_metadata,
            "original_topic": topic,
        }
        logger.info("Repackaged {} frames: {} -> {}", len(kept_frames), topic, output_topic)

    logger.info("Generating reversibility metadata...")
    comprehensive_metadata: dict[str, Any] = metadata_manager.generate_metadata(
        image_data, converted_video_data, conversion_config, episode_context=episode_context
    )

    mcap_writer.write_converted_mcap(converted_video_data, non_image_data, comprehensive_metadata, original_metadata)

    return MCAPConversionResult(
        converted_video_data=converted_video_data,
        image_data=image_data,
        non_image_data=non_image_data,
        original_metadata=original_metadata,
        used_topics=used_topics,
        total_frame_count=total_frame_count,
    )
