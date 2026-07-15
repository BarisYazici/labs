"""LeRobot Dataset Converter for MCAP CompressedVideo files.

Conversion pipeline (in order):
  1. Read MCAP  — extract compressed video, robot states, and actions via LeRobotMCAPReader.
  2. Decode frames — decompress each video stream into per-frame images via VideoFrameExtractor.
  3. Synchronize — resample all modalities to a common target-FPS grid via TemporalSynchronizer.
  4. Write Parquet — serialize synchronized observations to chunked Parquet files via LeRobotParquetWriter.
  5. Write videos — copy the raw compressed video bytes into LeRobot's directory layout via LeRobotVideoWriter.
  6. Write metadata — generate episodes.jsonl / tasks.jsonl / info.json / modality.json via LeRobotMetadataGenerator.
"""

import json
from pathlib import Path
from typing import Any

import numpy as np
from lerobot.datasets.compute_stats import get_feature_stats  # type: ignore[import-not-found]
from lerobot.datasets.utils import (  # type: ignore[import-not-found]
    DEFAULT_CHUNK_SIZE,
    DEFAULT_FEATURES,
)
from lerobot.datasets.video_utils import get_video_info  # type: ignore[import-not-found]
from loguru import logger

from lerobot_conversion.clock_sync_analyzer import ClockSyncAnalyzer
from lerobot_conversion.clock_sync_guard import build_clock_sync_samples, enforce_clock_sync
from lerobot_conversion.lerobot_mcap_reader import LeRobotMCAPReader
from lerobot_conversion.lerobot_metadata_generator import LeRobotMetadataGenerator
from lerobot_conversion.lerobot_parquet_writer import LeRobotParquetWriter
from lerobot_conversion.lerobot_utils import (
    get_action_names,
    get_observation_names,
    get_observation_state_feature_name,
    get_video_feature_name,
)
from lerobot_conversion.lerobot_video_writer import LeRobotVideoWriter
from lerobot_conversion.reversibility import FrameStamp, parse_reversibility
from lerobot_conversion.temporal_synchronizer import TemporalSynchronizer
from lerobot_conversion.topic_manifest import load_topic_manifest, validate_required_topics
from lerobot_conversion.video_frame_extractor import VideoFrameExtractor
from models.compressed_video_info import CompressedVideoInfo
from models.episode_metadata import EpisodeMetadata
from models.extracted_mcap_data import ExtractedMcapData
from models.feature import Feature, VideoFeature
from models.modality_config import ModalityConfig
from models.observation import Observation
from models.topic_statistics import TopicStatistics
from models.video_frame import VideoFrame


class LeRobotConverter:
    """Main converter for transforming MCAP files to LeRobot dataset format."""

    DEFAULT_TASK_NAME = "robot_demonstration"

    def __init__(  # noqa: PLR0913
        self,
        output_dir: Path,
        target_fps: float = 20.0,
        dataset_name: str = "robot_dataset",
        station_config_path: Path | None = None,
        recorder_config_path: Path | None = None,
        modality_config_path: Path | None = None,
    ) -> None:
        """Initialize LeRobot converter.

        Args:
            output_dir: Output directory for LeRobot dataset
            target_fps: Target frame rate for synchronization
            dataset_name: Name of the dataset
            station_config_path: Path to config_station.yml
            recorder_config_path: Path to config_data_recorder.yml
            modality_config_path: Path to modality.json defining state/annotation structure
        """
        self.output_dir: Path = output_dir
        self.target_fps: float = target_fps
        self.dataset_name: str = dataset_name

        # Create output directory
        self.output_dir.mkdir(parents=True, exist_ok=True)

        self.topic_manifest = load_topic_manifest(station_config_path, recorder_config_path)

        self.modality_config: ModalityConfig | None = (
            ModalityConfig.from_file(modality_config_path) if modality_config_path is not None else None
        )
        if self.modality_config is not None:
            logger.info(f"Loaded modality config from {modality_config_path}")

        # Initialize components
        self.mcap_reader: LeRobotMCAPReader = LeRobotMCAPReader(topic_manifest=self.topic_manifest)
        self.clock_sync_analyzer = ClockSyncAnalyzer()
        self.frame_extractor = VideoFrameExtractor(target_fps)
        self.synchronizer = TemporalSynchronizer(target_fps)
        self.parquet_writer = LeRobotParquetWriter(output_dir, self.topic_manifest, self.modality_config)
        self.video_writer = LeRobotVideoWriter(output_dir)
        self.metadata_generator = LeRobotMetadataGenerator(output_dir)

        # Cross-episode bookkeeping (shared by single + batch): task-name -> index (first-seen order,
        # written to tasks.jsonl and per parquet row) and a running global frame count for the
        # dataset-wide `index` column.
        self._task_index_by_name: dict[str, int] = {}
        self._global_frame_count: int = 0
        # Real per-episode normalisation stats (feature -> {min,max,mean,std,count}), episode order.
        self._episodes_stats: list[dict[str, Any]] = []

        logger.info(f"LeRobotConverter initialized: {output_dir}")

    def _resolve_task_index(self, task_name: str) -> int:
        """Register a task name (first-seen order) and return its stable index."""
        if task_name not in self._task_index_by_name:
            self._task_index_by_name[task_name] = len(self._task_index_by_name)
        return self._task_index_by_name[task_name]

    def _task_definitions(self) -> list[dict[str, Any]]:
        """All registered tasks as {task_index, task}, ordered by index (for tasks.jsonl)."""
        return [
            {"task_index": idx, "task": name}
            for name, idx in sorted(self._task_index_by_name.items(), key=lambda kv: kv[1])
        ]

    def _convert_episode_core(
        self, mcap_file: Path, episode_index: int, chunk_index: int | None
    ) -> dict[str, Any]:
        """Convert one MCAP file (steps 1-7) WITHOUT finalizing the dataset.

        Shared by ``convert_episode`` (single) and ``convert_episodes`` (batch). Returns
        the per-episode pieces the caller needs to finalize: episode metadata, video infos,
        observation/action names, and the task definition.
        """
        logger.info(f"Converting episode {episode_index}: {mcap_file}")

        if not mcap_file.exists():
            raise FileNotFoundError(f"MCAP file not found: {mcap_file}")

        if chunk_index is None:
            chunk_index = episode_index // DEFAULT_CHUNK_SIZE

        # Step 1: Extract data from MCAP
        extracted_data = self._extract_mcap_data(mcap_file)
        self._validate_extracted_data(extracted_data)
        task_definition = self._load_task_definition(extracted_data.metadata)

        # Step 2: Extract video frames on real per-frame capture time
        frame_stamps_by_topic = parse_reversibility(extracted_data.metadata)
        videos = {
            topic: self._extract_video_frames(
                topic, extracted_data.video_topics[topic], video, frame_stamps_by_topic.get(topic, [])
            )
            for topic, video in extracted_data.compressed_videos.items()
        }

        # Step 2b: Fail loud if publishers do not share a clock (before any alignment).
        self._verify_clock_sync(extracted_data, frame_stamps_by_topic)

        # Step 3: Synchronize all modalities
        synchronized_data = self.synchronizer.synchronize_episode_data(videos, extracted_data)

        # Step 4: Write synchronized data to Parquet (task index + running global frame index)
        task_index = self._resolve_task_index(str(task_definition["task"]))
        camera_topics = list(extracted_data.compressed_videos.keys())
        episode_meta, numeric_stats = self.parquet_writer.write_episode_data(
            synchronized_data, episode_index, chunk_index, task_index, self._global_frame_count
        )
        self._global_frame_count += len(synchronized_data)

        # Step 5: Encode synchronised frames into per-camera MP4s (one frame per row)
        video_infos = self._write_video_files(synchronized_data, camera_topics, episode_index, chunk_index)

        # Step 5b: Real normalisation stats for this episode (numeric from parquet + per-channel image)
        image_stats = self._compute_image_stats(synchronized_data, camera_topics)
        self._episodes_stats.append({**numeric_stats, **image_stats})

        # Step 6: Update episode metadata
        episode_meta.mcap_file = str(mcap_file)
        episode_meta.synchronized_frames = len(synchronized_data)
        episode_meta.tasks = [str(task_definition["task"])]

        # Step 7: Generate synchronization statistics
        sync_stats: dict[str, Any] = self.synchronizer.calculate_synchronization_stats(synchronized_data)
        episode_meta.sync_stats = sync_stats

        logger.info(f"Episode {episode_index} converted successfully")
        logger.info(f"Generated {len(synchronized_data)} synchronized observations")

        return {
            "episode_meta": episode_meta,
            "video_infos": video_infos,
            "observation_names": get_observation_names(synchronized_data[0]),
            "action_names": get_action_names(synchronized_data[0]),
            "task_definition": task_definition,
        }

    def convert_episode(
        self, mcap_file: Path, episode_index: int = 0, chunk_index: int | None = None
    ) -> dict[str, Any]:
        """Convert a single MCAP file to a one-episode LeRobot dataset.

        Args:
            mcap_file: Path to input MCAP file
            episode_index: Episode number
            chunk_index: Chunk number for organizing data. If omitted, derive it from episode_index.

        Returns:
            Episode conversion metadata
        """
        try:
            core = self._convert_episode_core(mcap_file, episode_index, chunk_index)
            metadata_files: dict[str, Path] = self.finalize_dataset(
                f"Single episode dataset converted from {mcap_file.name}",
                core["video_infos"],
                core["observation_names"],
                core["action_names"],
                [core["episode_meta"]],
                self._task_definitions(),
            )
            return {
                "episode_metadata": core["episode_meta"],
                "metadata_files": metadata_files,
                "dataset_dir": self.output_dir,
            }
        except Exception as e:
            logger.error(f"Failed to convert episode {episode_index}: {e}")
            raise

    def convert_episodes(self, mcap_files: list[Path]) -> dict[str, Any]:
        """Convert many MCAP files into ONE multi-episode LeRobot dataset.

        Episodes are converted sequentially with incrementing ``episode_index`` (only one
        episode's frames are held in memory at a time), then the dataset is finalized once
        so ``info.json`` / ``episodes.jsonl`` / ``tasks.jsonl`` aggregate every episode.
        Distinct task descriptions are de-duplicated into a single ``tasks.jsonl``.
        A file that fails to convert is skipped (logged) so one bad bag cannot abort the run.
        """
        if not mcap_files:
            raise ValueError("No MCAP files provided for batch conversion")

        episode_metas: list[EpisodeMetadata] = []
        last_core: dict[str, Any] | None = None
        video_infos: dict[str, dict[str, Any]] = {}

        for episode_index, mcap_file in enumerate(mcap_files):
            try:
                # Task indexing + global frame counting happen inside via the converter registry.
                core = self._convert_episode_core(Path(mcap_file), episode_index, chunk_index=None)
            except Exception as e:  # noqa: BLE001 — one bad bag must not abort the batch
                logger.error(f"Skipping episode {episode_index} ({mcap_file}): {e}")
                continue

            episode_metas.append(core["episode_meta"])
            video_infos = core["video_infos"]  # per-topic dims are identical across episodes
            last_core = core

        if last_core is None:
            raise RuntimeError("Batch conversion produced no episodes (all inputs failed)")

        logger.info(f"Converted {len(episode_metas)} episodes; finalizing dataset...")
        metadata_files: dict[str, Path] = self.finalize_dataset(
            f"Dataset of {len(episode_metas)} episodes converted from {len(mcap_files)} MCAP files",
            video_infos,
            last_core["observation_names"],
            last_core["action_names"],
            episode_metas,
            self._task_definitions(),
        )
        return {
            "episode_count": len(episode_metas),
            "metadata_files": metadata_files,
            "dataset_dir": self.output_dir,
        }

    def _default_task_definition(self) -> dict[str, Any]:
        """Return the default task definition for single-episode conversion."""
        return {"task_index": 0, "task": self.DEFAULT_TASK_NAME}

    def _load_task_definition(self, metadata: dict[str, Any]) -> dict[str, Any]:
        """Load a task definition from MCAP metadata when available."""
        episode_context = metadata.get("episode_context")
        if not isinstance(episode_context, dict):
            return self._default_task_definition()

        serialized_context = episode_context.get("data")
        if not isinstance(serialized_context, str):
            return self._default_task_definition()

        try:
            decoded_context = json.loads(serialized_context)
        except json.JSONDecodeError as exc:
            logger.warning(f"Failed to decode episode_context metadata: {exc}")
            return self._default_task_definition()

        task_description = decoded_context.get("task_description")
        if isinstance(task_description, str) and task_description.strip():
            return {"task_index": 0, "task": task_description.strip()}

        return self._default_task_definition()

    def finalize_dataset(  # noqa: PLR0913
        self,
        dataset_description: str,
        video_infos: dict[str, dict[str, Any]],
        observation_names: dict[str, list[str]],
        action_topics: list[str],
        episode_metadata: list[EpisodeMetadata],
        task_definitions: list[dict[str, Any]],
        additional_info: dict[str, Any] | None = None,
    ) -> dict[str, Path]:
        """Finalize dataset by generating all metadata files.

        Args:
            dataset_description: Human-readable dataset description to embed in metadata.
            video_infos: Video metadata per topic (codecs, dimensions, etc.).
            observation_names: Observation names grouped by modality.
            action_topics: Action topic names used in the dataset.
            episode_metadata: Episode-level metadata entries.
            task_definitions: Task definitions to write to tasks metadata.
            additional_info: Optional additional metadata to include.

        Returns:
            Dictionary of created metadata file paths.
        """
        logger.info("Finalizing LeRobot dataset...")

        # Create metadata files
        metadata_files = {}

        try:
            # Episodes metadata
            metadata_files["episodes"] = self.metadata_generator.write_episodes_metadata(episode_metadata)

            # Generate features
            features = self._generate_features(video_infos, observation_names, action_topics)

            # Episodes statistics metadata
            metadata_files["episodes_stats"] = self.metadata_generator.write_episodes_stats_metadata(
                self._episodes_stats
            )

            # Tasks metadata
            metadata_files["tasks"] = self.metadata_generator.write_tasks_metadata(task_definitions)

            # Dataset info
            metadata_files["info"] = self.metadata_generator.write_dataset_info(
                episode_metadata, features, int(self.target_fps), additional_info, task_definitions
            )

            # Modality metadata (written when a modality config is available)
            if self.modality_config is not None:
                metadata_files["modality"] = self.metadata_generator.write_modality_metadata(
                    self.modality_config.to_dict()
                )

            # Dataset README
            metadata_files["readme"] = self.metadata_generator.create_dataset_readme(
                self.dataset_name, dataset_description, fps=int(self.target_fps)
            )

            # Validate all metadata
            if self.metadata_generator.validate_metadata_files():
                logger.info("Dataset finalized successfully")
            else:
                logger.warning("Dataset finalized with validation warnings")

        except Exception as e:
            logger.error(f"Failed to finalize dataset: {e}")
            raise

        return metadata_files

    def _extract_mcap_data(self, mcap_file: Path) -> ExtractedMcapData:
        """Extract data from MCAP file."""
        extracted_data = self.mcap_reader.extract_lerobot_data(mcap_file)

        logger.info("Extracted MCAP data:")
        logger.info(f"  CompressedVideo topics: {list(extracted_data.compressed_videos.keys())}")
        logger.info(f"  Robot state topics: {list(extracted_data.robot_states.keys())}")
        logger.info(f"  Action topics: {list(extracted_data.actions.keys())}")

        return extracted_data

    def _validate_extracted_data(self, extracted_data: ExtractedMcapData) -> None:
        """Validate extracted MCAP data before conversion continues."""
        if self.topic_manifest is not None:
            validate_required_topics(
                self.topic_manifest,
                set(extracted_data.robot_states.keys()),
                set(extracted_data.actions.keys()),
                set(extracted_data.compressed_videos.keys()),
            )

        if extracted_data.compressed_videos:
            return

        available_modalities = []
        if extracted_data.robot_states:
            available_modalities.append(f"robot states: {list(extracted_data.robot_states.keys())}")
        if extracted_data.actions:
            available_modalities.append(f"actions: {list(extracted_data.actions.keys())}")

        available_summary = (
            "; ".join(available_modalities) if available_modalities else "no supported topics were extracted"
        )
        raise ValueError(
            "No compressed video topics were found in the input MCAP. "
            "The dataset builder requires at least one video stream."
            f"Available extracted data: {available_summary}."
        )

    def _verify_clock_sync(
        self,
        extracted_data: ExtractedMcapData,
        frame_stamps_by_topic: dict[str, list[FrameStamp]],
    ) -> None:
        """Verify all publishers share a clock before capture-time alignment.

        Builds per-topic ``(capture_ns, log_ns)`` samples from every header-bearing
        state/action topic and each camera's frame stamps, then runs the analyzer.
        Raises ``SynchronizationError`` (logging a per-topic report) on any violation,
        so a silently-misaligned dataset is never written.
        """
        samples = build_clock_sync_samples(
            extracted_data.robot_states,
            extracted_data.actions,
            frame_stamps_by_topic,
        )
        # Every camera is expected to carry capture stamps; a missing one would
        # silently fall back to log-time alignment, so treat it as a violation.
        enforce_clock_sync(
            samples,
            self.clock_sync_analyzer,
            expected_topics=list(extracted_data.compressed_videos.keys()),
        )

    def _extract_video_frames(
        self,
        topic: str,
        video_stats: TopicStatistics,
        compressed_video: CompressedVideoInfo,
        frame_stamps: list[FrameStamp],
    ) -> list[VideoFrame]:
        """Extract video frames from CompressedVideo data.

        When per-frame capture stamps are available (from ``reversibility_data``), decode
        every original frame in order and pair frame ``i`` with ``frame_stamps[i]`` so each
        :class:`VideoFrame` carries its real sensor capture time. Falls back to the fixed
        ``target_fps`` seek loop only when no stamps are present.
        """
        logger.info(f"Extracting frames from camera: {topic}")
        video_bytes = compressed_video.data

        if frame_stamps:
            return self.frame_extractor.extract_frames_with_stamps(video_bytes, frame_stamps)

        logger.warning(
            f"No reversibility frame stamps for {topic}; falling back to fixed {self.frame_extractor.target_fps} Hz "
            "seek extraction (frames aligned on arrival time, not capture time)"
        )
        return self.frame_extractor.extract_frames(
            video_bytes,
            video_stats.first_message_time_ns,
            video_stats.last_message_time_ns - video_stats.first_message_time_ns,
        )

    def _write_video_files(
        self,
        synchronized_data: list[Observation],
        camera_topics: list[str],
        episode_index: int,
        chunk_index: int,
    ) -> dict[str, dict[str, Any]]:
        """Encode one MP4 per camera from the SYNCHRONISED frames.

        We encode the synchronised frames (one per dataset row) at the exact target FPS
        rather than passing through the intermediate H.264 stream. That guarantees a real
        MP4 container whose frame pts (i/fps) match the parquet timestamp grid 1:1 — the
        native passthrough was a container-less elementary stream at a mismatched rate,
        which LeRobot cannot decode by timestamp.
        """
        video_infos = {}
        for camera_topic in camera_topics:
            frames = [
                obs.image[camera_topic].image for obs in synchronized_data if camera_topic in obs.image
            ]
            camera_alias = self.topic_manifest.get_image_alias(camera_topic) if self.topic_manifest else camera_topic
            camera_name: str = get_video_feature_name(camera_alias)

            video_file: Path = self.video_writer.encode_frames_as_video(
                frames, self.target_fps, camera_name, episode_index, chunk_index
            )

            video_info = get_video_info(video_file)
            video_infos[camera_topic] = video_info

            logger.info(f"video properties: {json.dumps(video_info)}")
        return video_infos

    def _compute_image_stats(
        self, synchronized_data: list[Observation], camera_topics: list[str]
    ) -> dict[str, dict[str, np.ndarray]]:
        """Per-channel image stats (mean/std/min/max in [0,1]) from sampled synchronised frames.

        LeRobot requires a stats entry for every image feature (make_dataset overrides the
        mean/std with ImageNet by default but still indexes the key, so a missing key errors).
        We sample up to 25 frames per camera to keep this cheap. Frames are cv2-decoded BGR
        HWC; we convert to RGB CHW to match how LeRobot decodes the mp4.
        """
        stats: dict[str, dict[str, np.ndarray]] = {}
        n = len(synchronized_data)
        if n == 0:
            return stats
        sample_idx = np.unique(np.linspace(0, n - 1, min(n, 25), dtype=int))
        for topic in camera_topics:
            frames = [
                np.transpose(synchronized_data[i].image[topic].image[:, :, ::-1], (2, 0, 1))
                for i in sample_idx
                if topic in synchronized_data[i].image
            ]
            if not frames:
                continue
            arr = np.stack(frames).astype(np.uint8)  # (K, C, H, W), RGB
            raw = get_feature_stats(arr, axis=(0, 2, 3), keepdims=True)
            alias = self.topic_manifest.get_image_alias(topic) if self.topic_manifest else topic
            key = get_video_feature_name(alias)
            stats[key] = {k: (v if k == "count" else np.squeeze(v / 255.0, axis=0)) for k, v in raw.items()}
        return stats

    def _generate_features(
        self, video_infos: dict[str, dict[str, Any]], observation_names: dict[str, list[str]], action_topics: list[str]
    ) -> dict[str, Feature]:
        """Generate feature definitions."""
        # This covers the default features:
        # - timestamp
        # - frame_index
        # - episode_index
        # - index
        # - task_index
        default_features: dict[str, Feature] = {
            k: Feature(dtype=v["dtype"], shape=v["shape"], names=v["names"]) for k, v in DEFAULT_FEATURES.items()
        }

        # Video features: one entry per camera, keyed by the observation.images.<alias> name
        video_features: dict[str, VideoFeature] = {}
        for topic, video_info in video_infos.items():
            alias = self.topic_manifest.get_image_alias(topic) if self.topic_manifest else topic
            feature_name = get_video_feature_name(alias)
            video_features[feature_name] = VideoFeature(
                names=["height", "width", "channels"],
                shape=(video_info["video.height"], video_info["video.width"], video_info["video.channels"]),
                video_info=video_info,
            )

        observation_state_features: dict[str, Feature] = {
            get_observation_state_feature_name(
                self.topic_manifest.get_state_alias(topic) if self.topic_manifest else topic
            ): Feature(dtype="float32", shape=(len(names),), names=names)
            for topic, names in observation_names.items()
        }

        action_features: dict[str, Feature] = {
            "action": Feature(
                dtype="float32",
                shape=(len(action_topics),),
                names=action_topics,
            ),
        }

        transition_features: dict[str, Feature] = {
            "next.reward": Feature(dtype="float32", shape=(1,), names=None),
            "next.done": Feature(dtype="bool", shape=(1,), names=None),
        }
        annotation_features: dict[str, Feature] = {
            "annotation.human.action.task_description": Feature(dtype="int64", shape=(1,), names=None),
            "annotation.human.validity": Feature(dtype="int64", shape=(1,), names=None),
        }

        # Flat concatenation of all per-topic observation state vectors
        observation_state_flat_features: dict[str, Feature] = {}
        flat_state_names: list[str] = []
        for topic, names in observation_names.items():
            alias = self.topic_manifest.get_state_alias(topic) if self.topic_manifest else topic
            for fn in names:
                flat_state_names.append(f"{alias}_{fn}")
        if flat_state_names:
            observation_state_flat_features["observation.state"] = Feature(
                dtype="float32",
                shape=(len(flat_state_names),),
                names=flat_state_names,
            )

        features: dict[str, Feature] = {
            **default_features,
            **video_features,
            **observation_state_features,
            **action_features,
            **transition_features,
            **annotation_features,
            **observation_state_flat_features,
        }
        return features

    def close(self) -> None:
        """Clean up resources."""
        if self.frame_extractor:
            self.frame_extractor.close()

        logger.info("LeRobotConverter closed")


def convert_mcap_to_lerobot(  # noqa: PLR0913
    mcap_file: Path,
    output_dir: Path,
    target_fps: float = 20.0,
    dataset_name: str = "robot_dataset",
    station_config_path: Path | None = None,
    recorder_config_path: Path | None = None,
    modality_config_path: Path | None = None,
) -> dict[str, Any]:
    """Convenience function to convert a single MCAP file to LeRobot format.

    Args:
        mcap_file: Path to MCAP file
        output_dir: Output directory for LeRobot dataset
        target_fps: Target frame rate
        dataset_name: Dataset name
        station_config_path: Path to config_station.yml
        recorder_config_path: Path to config_data_recorder.yml
        modality_config_path: Path to modality.json

    Returns:
        Conversion metadata
    """
    converter = LeRobotConverter(
        output_dir, target_fps, dataset_name, station_config_path, recorder_config_path, modality_config_path
    )

    try:
        return converter.convert_episode(mcap_file)

    finally:
        converter.close()
