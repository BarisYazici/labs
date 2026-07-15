"""Config-driven topic manifest for dataset extraction."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal, TypeVar

import yaml
from loguru import logger

from lerobot_conversion.lerobot_utils import get_safe_topic_name

TopicRole = Literal["image", "state", "action", "ignored"]
TopicMappedData = TypeVar("TopicMappedData")


@dataclass(frozen=True)
class DatasetTopicManifest:
    """Ordered topic manifest derived from station and recorder configs."""

    observation_image_topics: tuple[str, ...]
    observation_state_topics: tuple[str, ...]
    action_topics: tuple[str, ...]
    observation_image_aliases: dict[str, str]
    observation_state_aliases: dict[str, str]
    ignored_topics: frozenset[str]
    recorder_topics: frozenset[str]

    def classify_topic(self, topic_name: str) -> TopicRole | None:
        """Return the dataset role for a topic if it is part of the manifest."""
        if topic_name in self.ignored_topics:
            return "ignored"
        if topic_name in self.observation_image_topics:
            return "image"
        if topic_name in self.observation_state_topics:
            return "state"
        if topic_name in self.action_topics:
            return "action"
        return None

    def order_topics(
        self,
        values_by_topic: dict[str, TopicMappedData],
        ordered_topics: tuple[str, ...],
    ) -> dict[str, TopicMappedData]:
        """Return a dict ordered by the manifest topic order, keeping only configured topics."""
        return {topic: values_by_topic[topic] for topic in ordered_topics if topic in values_by_topic}

    def order_image_topics(self, values_by_topic: dict[str, TopicMappedData]) -> dict[str, TopicMappedData]:
        """Order image topics according to the manifest."""
        return self.order_topics(values_by_topic, self.observation_image_topics)

    def order_state_topics(self, values_by_topic: dict[str, TopicMappedData]) -> dict[str, TopicMappedData]:
        """Order observation state topics according to the manifest."""
        return self.order_topics(values_by_topic, self.observation_state_topics)

    def order_action_topics(self, values_by_topic: dict[str, TopicMappedData]) -> dict[str, TopicMappedData]:
        """Order action topics according to the manifest."""
        return self.order_topics(values_by_topic, self.action_topics)

    def get_image_alias(self, topic_name: str) -> str:
        """Return the configured alias for an image topic."""
        return self.observation_image_aliases.get(topic_name, get_safe_topic_name(topic_name))

    def get_state_alias(self, topic_name: str) -> str:
        """Return the configured alias for an observation state topic."""
        return self.observation_state_aliases.get(topic_name, get_safe_topic_name(topic_name))


def load_topic_manifest(  # noqa: C901
    station_config_path: Path | None,
    recorder_config_path: Path | None,
) -> DatasetTopicManifest | None:
    """Load an ordered topic manifest from station and recorder configs."""
    if station_config_path is None:
        if recorder_config_path is not None:
            logger.warning("Recorder config provided without station config; falling back to schema heuristics")
        return None

    station_config = _load_yaml_file(station_config_path)
    recorder_topics = _load_recorder_topics(recorder_config_path)

    embodiment = station_config.get("embodiment", {})
    teleop_robots = embodiment.get("teleop_robots") or []
    observer_devices = embodiment.get("observer_devices") or []

    observation_image_topics: list[str] = []
    observation_state_topics: list[str] = []
    action_topics: list[str] = []
    ignored_topics: list[str] = []
    observation_image_aliases: dict[str, str] = {}
    observation_state_aliases: dict[str, str] = {}

    for observer in observer_devices:
        observer_id = str(observer.get("id", "observer"))
        observer_type = observer.get("type")
        config = observer.get("config", {})

        if observer_type in {"REALSENSE_CAMERA", "ZED_CAMERA"}:
            image_topics_with_aliases = _extract_image_topics(config, observer_id)
            for topic, alias in image_topics_with_aliases:
                observation_image_topics.append(topic)
                observation_image_aliases.setdefault(topic, alias)
        elif observer_type == "ROBOT_OBSERVER":
            for topic in config.get("topics") or []:
                observation_state_topics.append(topic)
                observation_state_aliases.setdefault(str(topic), _build_state_alias(observer_id, str(topic)))

    for teleop_robot in teleop_robots:
        config = teleop_robot.get("config", {})

        leader_topic = config.get("leader_topic")
        if leader_topic:
            ignored_topics.append(leader_topic)

        follower_topic = config.get("follower_topic")
        if follower_topic:
            action_topics.append(follower_topic)

        observation_state_topics.extend(config.get("observer_topics") or [])
        for topic in config.get("observer_topics") or []:
            observation_state_aliases.setdefault(str(topic), get_safe_topic_name(str(topic)))

    observation_image_topics = _deduplicate_preserve_order(observation_image_topics)
    observation_state_topics = _deduplicate_preserve_order(observation_state_topics)
    action_topics = _deduplicate_preserve_order(action_topics)
    ignored_topics = _deduplicate_preserve_order(ignored_topics)

    if recorder_topics:
        observation_image_topics = _filter_recorded_image_topics(observation_image_topics, recorder_topics)
        observation_state_topics = _filter_recorded_topics(
            observation_state_topics, recorder_topics, "observation state"
        )
        action_topics = _filter_recorded_topics(action_topics, recorder_topics, "action")

    observation_image_topic_pairs = [
        (_to_processed_video_topic(topic), observation_image_aliases[topic]) for topic in observation_image_topics
    ]
    observation_image_topics = _deduplicate_preserve_order([topic for topic, _ in observation_image_topic_pairs])
    observation_image_aliases = {
        topic: alias for topic, alias in observation_image_topic_pairs if topic in observation_image_topics
    }
    observation_state_aliases = {
        topic: observation_state_aliases[topic]
        for topic in observation_state_topics
        if topic in observation_state_aliases
    }

    return DatasetTopicManifest(
        observation_image_topics=tuple(observation_image_topics),
        observation_state_topics=tuple(observation_state_topics),
        action_topics=tuple(action_topics),
        observation_image_aliases=observation_image_aliases,
        observation_state_aliases=observation_state_aliases,
        ignored_topics=frozenset(ignored_topics),
        recorder_topics=frozenset(recorder_topics),
    )


def validate_required_topics(
    manifest: DatasetTopicManifest,
    extracted_state_topics: set[str],
    extracted_action_topics: set[str],
    extracted_image_topics: set[str] | None = None,
) -> None:
    """Fail loud (no silent zero/short vectors) when a manifest topic is absent from the bag."""
    missing = [f"state:{t}" for t in manifest.observation_state_topics if t not in extracted_state_topics]
    missing += [f"action:{t}" for t in manifest.action_topics if t not in extracted_action_topics]
    # Image validation is opt-in: callers that have decoded the processed video topics pass
    # them so a bag missing the ffmpeg-derived .../compressed_video streams fails loud instead
    # of silently exporting an episode with fewer cameras than the station manifest declares.
    if extracted_image_topics is not None:
        missing += [f"image:{t}" for t in manifest.observation_image_topics if t not in extracted_image_topics]
    if missing:
        raise ValueError(
            f"MCAP is missing required modality topics: {', '.join(missing)}. "
            "Episodes recorded before the cartesian-pose topics were added cannot produce "
            "pose actions — re-record, or export with the pre-Phase-2 deployment configs."
        )


def _load_yaml_file(path: Path) -> dict[str, Any]:
    if not path.exists():
        raise FileNotFoundError(f"Config file not found: {path}")

    with open(path, encoding="utf-8") as file_handle:
        raw = yaml.safe_load(file_handle) or {}

    if not isinstance(raw, dict):
        raise ValueError(f"Expected mapping at top level for config file: {path}")

    return raw


def _load_recorder_topics(path: Path | None) -> set[str]:
    if path is None:
        return set()

    recorder_config = _load_yaml_file(path)
    ros_topics = recorder_config.get("ros_topics") or []

    if not isinstance(ros_topics, list):
        raise ValueError(f"Expected ros_topics to be a list in recorder config: {path}")

    return {str(topic) for topic in ros_topics}


def _extract_image_topics(config: dict[str, Any], observer_id: str) -> list[tuple[str, str]]:
    topic_configs: list[tuple[str, str]] = []
    for config_name, value in config.items():
        if isinstance(value, dict) and isinstance(value.get("topic"), str):
            topic_configs.append((value["topic"], _build_camera_alias(observer_id, str(config_name), config)))
    return topic_configs


def _deduplicate_preserve_order(topics: list[str]) -> list[str]:
    seen: set[str] = set()
    ordered_topics: list[str] = []
    for topic in topics:
        if topic not in seen:
            seen.add(topic)
            ordered_topics.append(topic)
    return ordered_topics


def _filter_recorded_topics(topics: list[str], recorder_topics: set[str], label: str) -> list[str]:
    filtered_topics: list[str] = []
    for topic in topics:
        if topic in recorder_topics:
            filtered_topics.append(topic)
        else:
            logger.warning(f"Skipping configured {label} topic not present in recorder config: {topic}")
    return filtered_topics


def _filter_recorded_image_topics(topics: list[str], recorder_topics: set[str]) -> list[str]:
    # Station config intentionally lists the raw image_rect_color topic (the UI's live preview
    # subscribes it directly), while the recorder captures the H.264 .../ffmpeg variant. Treat
    # the two forms as equivalent here so the manifest still resolves to the processed
    # .../compressed_video topic the data-processor writes; see config_station.yml comment.
    filtered_topics: list[str] = []
    for topic in topics:
        if topic in recorder_topics or f"{topic}/ffmpeg" in recorder_topics:
            filtered_topics.append(topic)
        else:
            logger.warning(f"Skipping configured observation image topic not present in recorder config: {topic}")
    return filtered_topics


def _build_camera_alias(observer_id: str, config_name: str, config: dict[str, Any]) -> str:
    image_config_names = [
        name for name, value in config.items() if isinstance(value, dict) and isinstance(value.get("topic"), str)
    ]
    if len(image_config_names) == 1:
        return get_safe_topic_name(observer_id)
    return get_safe_topic_name(f"{observer_id}_{config_name}")


def _build_state_alias(observer_id: str, topic_name: str) -> str:
    topic_suffix = topic_name.rstrip("/").rsplit("/", maxsplit=1)[-1]
    return get_safe_topic_name(f"{observer_id}_{topic_suffix}")


def _to_processed_video_topic(topic_name: str) -> str:
    # fr3_station records the ZED wrapper's H.264 image_transport topic
    # (.../image_rect_color/ffmpeg); the data-processor repackages it to the same
    # .../compressed_video topic as the legacy raw-Image path. Strip the transport
    # suffix so both recorder topic forms map to the identical processed topic.
    base_topic = topic_name[: -len("/ffmpeg")] if topic_name.endswith("/ffmpeg") else topic_name

    # Mirrors IMAGE_TOPIC_SUFFIXES in
    # data-processor/src/services/mcap_conversion_core.py -- separate package/deployable, no
    # shared import path, so keep the two lists in sync by hand if either changes.
    suffixes_to_replace = ("image_raw", "image_rect_raw", "image_rect_color")

    for suffix in suffixes_to_replace:
        if base_topic.endswith(suffix):
            return base_topic[: -len(suffix)] + "compressed_video"

    return base_topic.rstrip("/") + "/compressed_video"
