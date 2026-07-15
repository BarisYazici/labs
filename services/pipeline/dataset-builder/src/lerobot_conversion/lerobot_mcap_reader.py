"""LeRobot MCAP Reader for extracting CompressedVideo and robot state data."""

import json
from itertools import pairwise
from pathlib import Path
from typing import Any

import mcap.reader
from foxglove.schemas import CompressedVideo
from geometry_msgs.msg import PoseStamped, TwistStamped, WrenchStamped  # type: ignore[import-not-found]
from loguru import logger
from mcap.records import Channel, Message, Schema
from mcap_protobuf.decoder import DecoderFactory as ProtobufDecoderFactory
from mcap_ros2.decoder import DecoderFactory
from sensor_msgs.msg import JointState  # type: ignore[import-not-found]
from std_msgs.msg import Bool, Float32  # type: ignore[import-not-found]

from lerobot_conversion.droid_conventions import (
    CARTESIAN_POSITION_NAMES,
    pose_quat_to_cartesian_position,
    robotiq_knuckle_to_droid_gripper,
    width_pct_to_droid_gripper,
)
from lerobot_conversion.reversibility import parse_reversibility, ros_stamp_to_ns
from lerobot_conversion.topic_manifest import DatasetTopicManifest
from models.compressed_video_info import CompressedVideoInfo
from models.extracted_mcap_data import ExtractedMcapData
from models.mcap_summary import McapSummary
from models.robot_action import RobotAction
from models.robot_state import RobotState
from models.topic_info import TopicInfo
from models.topic_statistics import TopicStatistics


class LeRobotMCAPReader:
    """MCAP reader specialized for LeRobot dataset conversion."""

    def __init__(self, topic_manifest: DatasetTopicManifest | None = None) -> None:
        """Initialize LeRobot MCAP reader."""
        logger.info("LeRobot MCAP Reader initialized")
        self.topic_manifest = topic_manifest

    @staticmethod
    def _build_decoder_factories() -> list[Any]:
        """Fresh ROS 2 CDR + Foxglove protobuf decoder factories.

        Built PER FILE, never shared across episodes: mcap_ros2 memoizes generated decoders by
        schema id, and schema ids are file-local, so reusing one factory across bags can decode
        episode N's messages with episode N-1's cached decoder (silent corruption / spurious
        "buffer too small" errors on otherwise-valid messages).
        """
        return [DecoderFactory(), ProtobufDecoderFactory()]

    def extract_lerobot_data(self, mcap_path: Path) -> ExtractedMcapData:
        """Extract all data needed for LeRobot conversion."""
        logger.info("Extracting data for LeRobot conversion...")

        compressed_videos: dict[str, CompressedVideoInfo] = {}
        robot_states: dict[str, list[RobotState]] = {}
        actions: dict[str, list[RobotAction]] = {}
        metadata: dict[str, Any] = {}

        try:
            decoder_factories = self._build_decoder_factories()
            with open(mcap_path, "rb") as f:
                reader = mcap.reader.make_reader(f, decoder_factories=decoder_factories)
                mcap_summary = self._get_mcap_summary(reader)

                logger.info(f"Found topics: {list(mcap_summary.topics.keys())}")

                message_count = 0

                # Only decode topics we actually consume (image/state/action). Decoding ignored
                # topics like /rosout or /tf is wasted work and, worse, a single message with a
                # non-UTF-8 string field raises inside the decoder generator and aborts the whole
                # episode. Restricting the topic set keeps one bad log line from killing extraction.
                decode_topics: list[str] | None = None
                if self.topic_manifest is not None:
                    decode_topics = [
                        topic
                        for topic in mcap_summary.topics
                        if self.topic_manifest.classify_topic(topic) in ("image", "state", "action")
                    ]

                # Resilient per-message decode: iterate UNDECODED messages and decode each one
                # individually so a single truncated/corrupt record (e.g. the partial final
                # message of a force-stopped recording) is skipped instead of aborting the episode.
                # iter_decoded_messages() dies on the first bad message with no way to resume.
                decoder_cache: dict[int, Any] = {}

                def _decoder_for(channel: Any, schema: Any) -> Any:  # noqa: ANN401
                    if channel.id not in decoder_cache:
                        decoder = None
                        for factory in decoder_factories:
                            decoder = factory.decoder_for(channel.message_encoding, schema)
                            if decoder is not None:
                                break
                        decoder_cache[channel.id] = decoder
                    return decoder_cache[channel.id]

                skipped_count = 0
                for schema, channel, message in reader.iter_messages(topics=decode_topics):
                    decoder = _decoder_for(channel, schema)
                    if decoder is None:
                        continue
                    try:
                        ros_message = decoder(message.data)
                    except Exception as e:  # noqa: BLE001 — skip a single corrupt record, keep the episode
                        skipped_count += 1
                        logger.warning(f"Skipping undecodable message on {channel.topic} @ {message.log_time}: {e}")
                        continue

                    message_count += 1
                    if message_count % 5000 == 0:
                        logger.info(f"Processed {message_count} messages...")

                    try:
                        self._handle_message(
                            channel.topic, schema, message, ros_message, compressed_videos, robot_states, actions
                        )
                    except Exception as e:
                        logger.error(f"Error processing message {message.log_time} on topic {channel.topic}: {e}")

                if skipped_count:
                    logger.warning(f"Skipped {skipped_count} undecodable messages during extraction")

                logger.info(f"Extracted {message_count} total messages")

                if self.topic_manifest is not None:
                    compressed_videos = self.topic_manifest.order_image_topics(compressed_videos)
                    robot_states = self.topic_manifest.order_state_topics(robot_states)
                    actions = self.topic_manifest.order_action_topics(actions)

                # Extract original metadata
                metadata = self._extract_metadata(reader)

                robot_state_topics = {topic: self._get_stats(states) for topic, states in robot_states.items()}
                action_topics = {topic: self._get_stats(action) for topic, action in actions.items()}
                video_topics = {
                    topic: self._get_video_stats(topic, video, metadata) for topic, video in compressed_videos.items()
                }

                return ExtractedMcapData(
                    compressed_videos=compressed_videos,
                    video_topics=video_topics,
                    robot_states=robot_states,
                    robot_state_topics=robot_state_topics,
                    actions=actions,
                    action_topics=action_topics,
                    metadata=metadata,
                    mcap_summary=mcap_summary,
                )

        except Exception as e:
            logger.error(f"Failed to extract mcap data from {mcap_path}: {e}")
            raise

    def _handle_message(  # noqa: PLR0913
        self,
        topic_name: str,
        schema: Schema | None,
        message: Message,
        ros_message: Any,  # noqa: ANN401
        compressed_videos: dict[str, CompressedVideoInfo],
        robot_states: dict[str, list[RobotState]],
        actions: dict[str, list[RobotAction]],
    ) -> None:
        if self.topic_manifest is not None:
            self._handle_manifest_message(
                topic_name, schema, message, ros_message, compressed_videos, robot_states, actions
            )
            return

        logger.warning(
            f"No topic manifest provided, processing all topics with best-effort handling. Topic: {topic_name}"
        )
        if self._is_ignored_topic(topic_name, schema):
            pass
        elif self._is_compressed_video(schema):
            self._handle_compressed_video(topic_name, message, ros_message, compressed_videos)
        elif self._is_joint_state(schema):
            self._handle_joint_state(topic_name, message, ros_message, robot_states)
        elif self._is_pose_stamped(schema):
            self._handle_pose_stamped(topic_name, message, ros_message, robot_states)
        elif self._is_twist_stamped(schema):
            self._handle_twist_stamped(topic_name, message, ros_message, actions)
        elif self._is_wrench_stamped(schema):
            self._handle_wrench_stamped(topic_name, message, ros_message, robot_states)
        elif self._is_float_32(schema):
            self._handle_float32(topic_name, message, ros_message, robot_states, actions)
        elif self._is_bool(schema):
            self._handle_bool(topic_name, message, ros_message, robot_states)
        else:
            logger.info(f"Ignoring unsupported topic {topic_name} with schema {schema.name if schema else 'None'}")

    def _handle_manifest_message(  # noqa: PLR0913
        self,
        topic_name: str,
        schema: Schema | None,
        message: Message,
        ros_message: Any,  # noqa: ANN401
        compressed_videos: dict[str, CompressedVideoInfo],
        robot_states: dict[str, list[RobotState]],
        actions: dict[str, list[RobotAction]],
    ) -> None:
        topic_role = self.topic_manifest.classify_topic(topic_name) if self.topic_manifest is not None else None

        if topic_role == "ignored":
            return
        if topic_role == "image":
            if self._is_compressed_video(schema):
                self._handle_compressed_video(topic_name, message, ros_message, compressed_videos)
            return
        if topic_role == "state":
            self._handle_state_topic(topic_name, schema, message, ros_message, robot_states)
            return
        if topic_role == "action":
            self._handle_action_topic(topic_name, schema, message, ros_message, actions)
            return

        if self._is_ignored_topic(topic_name, schema):
            return

        logger.info(
            f"Ignoring topic outside configured manifest {topic_name} with schema {schema.name if schema else 'None'}"
        )

    def _handle_state_topic(
        self,
        topic_name: str,
        schema: Schema | None,
        message: Message,
        ros_message: Any,  # noqa: ANN401
        robot_states: dict[str, list[RobotState]],
    ) -> None:
        if self._is_joint_state(schema):
            if self._is_gripper_joint_state(topic_name):
                self._handle_gripper_joint_state(topic_name, message, ros_message, robot_states)
            else:
                self._handle_joint_state(topic_name, message, ros_message, robot_states)
        elif self._is_pose_stamped(schema):
            self._handle_pose_stamped(topic_name, message, ros_message, robot_states)
        elif self._is_wrench_stamped(schema):
            self._handle_wrench_stamped(topic_name, message, ros_message, robot_states)
        elif self._is_bool(schema):
            self._handle_bool(topic_name, message, ros_message, robot_states)
        elif self._is_float_32(schema):
            self._handle_float32_state(topic_name, message, ros_message, robot_states)
        else:
            logger.info(
                "Ignoring configured observation topic {} with unsupported schema {}",
                topic_name,
                schema.name if schema else "None",
            )

    def _handle_action_topic(
        self,
        topic_name: str,
        schema: Schema | None,
        message: Message,
        ros_message: Any,  # noqa: ANN401
        actions: dict[str, list[RobotAction]],
    ) -> None:
        if self._is_joint_state(schema):
            self._handle_joint_state_action(topic_name, message, ros_message, actions)
        elif self._is_pose_stamped(schema):
            self._handle_pose_stamped_action(topic_name, message, ros_message, actions)
        elif self._is_twist_stamped(schema):
            self._handle_twist_stamped(topic_name, message, ros_message, actions)
        elif self._is_float_32(schema):
            self._handle_gripper_action(topic_name, message, ros_message, actions)
        else:
            logger.info(
                "Ignoring configured action topic {} with unsupported schema {}",
                topic_name,
                schema.name if schema else "None",
            )

    def _is_ignored_topic(self, topic_name: str, schema: Schema | None) -> bool:
        ignored_topics = {"/rosout", "/tf", "/tf_static", "/parameter_events"}
        return topic_name in ignored_topics or (schema is not None and schema.name == "sensor_msgs/msg/CompressedImage")

    def _is_compressed_video(self, schema: Schema | None) -> bool:
        return schema is not None and schema.name == "foxglove.CompressedVideo"

    def _is_joint_state(self, schema: Schema | None) -> bool:
        return schema is not None and schema.name == "sensor_msgs/msg/JointState"

    def _is_pose_stamped(self, schema: Schema | None) -> bool:
        return schema is not None and schema.name == "geometry_msgs/msg/PoseStamped"

    def _is_twist_stamped(self, schema: Schema | None) -> bool:
        return schema is not None and schema.name == "geometry_msgs/msg/TwistStamped"

    def _is_wrench_stamped(self, schema: Schema | None) -> bool:
        return schema is not None and schema.name == "geometry_msgs/msg/WrenchStamped"

    def _is_float_32(self, schema: Schema | None) -> bool:
        return schema is not None and schema.name == "std_msgs/msg/Float32"

    def _is_bool(self, schema: Schema | None) -> bool:
        return schema is not None and schema.name == "std_msgs/msg/Bool"

    def _is_gripper_action(self, topic_name: str) -> bool:
        # /franka_gello/left/gripper/gripper_client/target_gripper_width_percent
        # /franka_gello/right/gripper/gripper_client/target_gripper_width_percent
        # /robotiq_gripper/left/f_30hz/robotiq_2f_gripper/binary_command
        # /robotiq_gripper/right/f_30hz/robotiq_2f_gripper/binary_command
        return "gripper" in topic_name.lower() and (
            "target_gripper_width_percent" in topic_name.lower() or "binary_command" in topic_name.lower()
        )

    def _is_gripper_state(self, topic_name: str) -> bool:
        """Determine if the topic is a gripper state topic."""
        # /robotiq_gripper/right/f_30hz/robotiq_2f_gripper/finger_distance_mm
        return "gripper" in topic_name.lower() and ("finger_distance_mm" in topic_name.lower())

    def _is_gripper_joint_state(self, topic_name: str) -> bool:
        """Determine if a JointState topic is the Robotiq gripper's own joint_states.

        Applies to every station: all rigs use the Robotiq 2F-85. e.g.
        /fr3/follower/gripper/joint_states.
        """
        t = topic_name.rstrip("/")
        return "gripper" in t.lower() and t.endswith("joint_states")

    def _get_mcap_summary(self, reader: mcap.reader.McapReader) -> McapSummary:
        summary = reader.get_summary()

        if not summary:
            raise Exception("Failed to get MCAP summary")

        channels = summary.channels
        statistics = summary.statistics
        channel_message_counts = statistics.channel_message_counts if statistics else {}
        schemas = summary.schemas

        topics = {
            channel.topic: self._get_topic_info_from_channel(
                channel, channel_message_counts.get(channel_id), schemas.get(channel_id)
            )
            for channel_id, channel in channels.items()
        }

        return McapSummary(topics=topics, statistics=statistics)

    def _get_topic_info_from_channel(
        self, channel: Channel, channel_message_count: int | None, schema: Schema | None
    ) -> TopicInfo:
        return TopicInfo(
            schema_name=schema.name if schema else "unknown",
            encoding=schema.encoding if schema else "unknown",
            message_encoding=channel.message_encoding,
            message_count=channel_message_count or 0,
        )

    def _handle_compressed_video(
        self,
        topic_name: str,
        message: Message,
        ros_message: CompressedVideo,
        compressed_videos: dict[str, CompressedVideoInfo],
    ) -> None:
        """Handle CompressedVideo message extraction."""
        try:
            # Extract video data from Foxglove CompressedVideo protobuf
            # Access attributes with getattr for safety since protobuf message structure may vary
            video_format = getattr(ros_message, "format", "unknown")  # Should be "mp4" or similar
            video_data_bytes = getattr(ros_message, "data", b"")  # The actual MP4/AV1 video bytes
            video_data = CompressedVideoInfo(
                timestamp_ns=message.log_time,
                publish_time_ns=message.publish_time,
                format=video_format,
                data=bytes(video_data_bytes),
            )

            compressed_videos[topic_name] = video_data

            logger.info(
                f"Extracted CompressedVideo from {topic_name}: {len(video_data.data)} bytes, "
                f"format: {video_data.format}"
            )

        except Exception as e:
            logger.error(f"Failed to extract CompressedVideo from {topic_name}: {e}")

    def _handle_joint_state(
        self,
        topic_name: str,
        message: Message,
        ros_message: JointState,
        robot_states: dict[str, list[RobotState]],
    ) -> None:
        """Handle JointState message extraction."""
        try:
            robot_state = RobotState(
                timestamp_ns=ros_stamp_to_ns(ros_message.header.stamp.sec, ros_message.header.stamp.nanosec),
                publish_time_ns=message.publish_time,
                log_time_ns=message.log_time,
                names=list(ros_message.name),  # Joint names
                values=list(ros_message.position),  # Joint positions
            )

            if topic_name not in robot_states:
                robot_states[topic_name] = []

            robot_states[topic_name].append(robot_state)

        except Exception as e:
            logger.error(f"Failed to extract JointState from {topic_name}: {e}")

    def _handle_gripper_joint_state(
        self,
        topic_name: str,
        message: Message,
        ros_message: JointState,
        robot_states: dict[str, list[RobotState]],
    ) -> None:
        """Handle the Robotiq gripper's own JointState (knuckle position) as gripper_position.

        Applies to every station (all rigs are Robotiq 2F-85). Maps the knuckle joint
        position (0.0 rad=open .. 0.8 rad=closed) to DROID gripper_position (0=open..1=closed).
        """
        try:
            robot_state = RobotState(
                timestamp_ns=ros_stamp_to_ns(ros_message.header.stamp.sec, ros_message.header.stamp.nanosec),
                publish_time_ns=message.publish_time,
                log_time_ns=message.log_time,
                names=["gripper_position"],
                values=[robotiq_knuckle_to_droid_gripper(float(ros_message.position[0]))],
            )

            if topic_name not in robot_states:
                robot_states[topic_name] = []

            robot_states[topic_name].append(robot_state)

        except Exception as e:
            logger.error(f"Failed to extract gripper JointState from {topic_name}: {e}")

    def _handle_pose_stamped(
        self,
        topic_name: str,
        message: Message,
        ros_message: PoseStamped,
        robot_states: dict[str, list[RobotState]],
    ) -> None:
        """Handle PoseStamped message extraction (DROID cartesian_position[6] observation.state)."""
        try:
            position = ros_message.pose.position
            orientation = ros_message.pose.orientation

            robot_state = RobotState(
                timestamp_ns=ros_stamp_to_ns(ros_message.header.stamp.sec, ros_message.header.stamp.nanosec),
                publish_time_ns=message.publish_time,
                log_time_ns=message.log_time,
                values=pose_quat_to_cartesian_position(
                    [position.x, position.y, position.z],
                    [orientation.x, orientation.y, orientation.z, orientation.w],
                ),
                names=list(CARTESIAN_POSITION_NAMES),
            )

            if topic_name not in robot_states:
                robot_states[topic_name] = []

            robot_states[topic_name].append(robot_state)

        except Exception as e:
            logger.error(f"Failed to extract PoseStamped from {topic_name}: {e}")

    def _handle_joint_state_action(
        self,
        topic_name: str,
        message: Message,
        ros_message: JointState,
        actions: dict[str, list[RobotAction]],
    ) -> None:
        """Handle JointState message extraction for action topics."""
        try:
            action = RobotAction(
                timestamp_ns=ros_stamp_to_ns(ros_message.header.stamp.sec, ros_message.header.stamp.nanosec),
                publish_time_ns=message.publish_time,
                log_time_ns=message.log_time,
                names=list(ros_message.name),
                values=list(ros_message.position),
            )

            if topic_name not in actions:
                actions[topic_name] = []

            actions[topic_name].append(action)

        except Exception as e:
            logger.error(f"Failed to extract JointState action from {topic_name}: {e}")

    def _handle_pose_stamped_action(
        self,
        topic_name: str,
        message: Message,
        ros_message: PoseStamped,
        actions: dict[str, list[RobotAction]],
    ) -> None:
        """Handle PoseStamped message extraction for action topics.

        DROID-faithful commanded ABSOLUTE cartesian pose, pre-IK (cartesian_position[6]).
        """
        try:
            position = ros_message.pose.position
            orientation = ros_message.pose.orientation

            action = RobotAction(
                timestamp_ns=ros_stamp_to_ns(ros_message.header.stamp.sec, ros_message.header.stamp.nanosec),
                publish_time_ns=message.publish_time,
                log_time_ns=message.log_time,
                values=pose_quat_to_cartesian_position(
                    [position.x, position.y, position.z],
                    [orientation.x, orientation.y, orientation.z, orientation.w],
                ),
                names=list(CARTESIAN_POSITION_NAMES),
            )

            if topic_name not in actions:
                actions[topic_name] = []

            actions[topic_name].append(action)

        except Exception as e:
            logger.error(f"Failed to extract PoseStamped action from {topic_name}: {e}")

    def _handle_twist_stamped(
        self,
        topic_name: str,
        message: Message,
        ros_message: TwistStamped,
        actions: dict[str, list[RobotAction]],
    ) -> None:
        """Handle TwistStamped message extraction."""
        try:
            linear = ros_message.twist.linear
            angular = ros_message.twist.angular

            # Flatten linear and angular into a single list
            twist_values = [
                linear.x,
                linear.y,
                linear.z,
                angular.x,
                angular.y,
                angular.z,
            ]

            action = RobotAction(
                timestamp_ns=ros_stamp_to_ns(ros_message.header.stamp.sec, ros_message.header.stamp.nanosec),
                publish_time_ns=message.publish_time,
                log_time_ns=message.log_time,
                values=twist_values,
                names=[
                    "linear_x",
                    "linear_y",
                    "linear_z",
                    "angular_x",
                    "angular_y",
                    "angular_z",
                ],
            )

            if topic_name not in actions:
                actions[topic_name] = []

            actions[topic_name].append(action)

        except Exception as e:
            logger.error(f"Failed to extract TwistStamped from {topic_name}: {e}")

    def _handle_wrench_stamped(
        self,
        topic_name: str,
        message: Message,
        ros_message: WrenchStamped,
        robot_states: dict[str, list[RobotState]],
    ) -> None:
        """Handle WrenchStamped message extraction."""
        try:
            force = ros_message.wrench.force
            torque = ros_message.wrench.torque

            wrench_values = [
                force.x,
                force.y,
                force.z,
                torque.x,
                torque.y,
                torque.z,
            ]

            robot_state = RobotState(
                timestamp_ns=ros_stamp_to_ns(ros_message.header.stamp.sec, ros_message.header.stamp.nanosec),
                publish_time_ns=message.publish_time,
                log_time_ns=message.log_time,
                values=wrench_values,
                names=[
                    "force_x",
                    "force_y",
                    "force_z",
                    "torque_x",
                    "torque_y",
                    "torque_z",
                ],
            )

            if topic_name not in robot_states:
                robot_states[topic_name] = []

            robot_states[topic_name].append(robot_state)

        except Exception as e:
            logger.error(f"Failed to extract WrenchStamped from {topic_name}: {e}")

    def _handle_float32(
        self,
        topic_name: str,
        message: Message,
        ros_message: Float32,
        robot_states: dict[str, list[RobotState]],
        actions: dict[str, list[RobotAction]],
    ) -> None:
        """Handle Float32 message extraction."""
        if self._is_gripper_action(topic_name):
            self._handle_gripper_action(topic_name, message, ros_message, actions)
        elif self._is_gripper_state(topic_name):
            self._handle_gripper_state(topic_name, message, ros_message, robot_states)
        else:
            logger.info(f"Ignoring unsupported topic {topic_name} with schema std_msgs/msg/Float32")

    def _handle_float32_state(
        self,
        topic_name: str,
        message: Message,
        ros_message: Float32,
        robot_states: dict[str, list[RobotState]],
    ) -> None:
        """Handle Float32 message extraction for configured observation topics."""
        try:
            if topic_name not in robot_states:
                robot_states[topic_name] = []

            robot_state = RobotState(
                timestamp_ns=message.log_time,
                publish_time_ns=message.publish_time,
                log_time_ns=message.log_time,
                names=["value"],
                values=[float(ros_message.data)],
            )

            robot_states[topic_name].append(robot_state)

        except Exception as e:
            logger.error(f"Failed to extract Float32 state from {topic_name}: {e}")

    def _handle_bool(
        self,
        topic_name: str,
        message: Message,
        ros_message: Bool,
        robot_states: dict[str, list[RobotState]],
    ) -> None:
        """Handle Bool message extraction."""
        try:
            if topic_name not in robot_states:
                robot_states[topic_name] = []

            robot_state = RobotState(
                timestamp_ns=message.log_time,
                publish_time_ns=message.publish_time,
                log_time_ns=message.log_time,
                values=[1.0 if bool(ros_message.data) else -1.0],  # -1.0 for False, 1.0 for True
                names=["value"],  # Use hard coded topic name
            )

            robot_states[topic_name].append(robot_state)

        except Exception as e:
            logger.error(f"Failed to extract Bool state from {topic_name}: {e}")

    def _handle_gripper_action(
        self, topic_name: str, message: Message, ros_message: Float32, actions: dict[str, list[RobotAction]]
    ) -> None:
        """Handle gripper action message extraction.

        `target_gripper_width_percent`: 1.0 = open width -> mapped to DROID gripper_position
        (0.0 = open, 1.0 = closed) via width_pct_to_droid_gripper.
        """
        try:
            if topic_name not in actions:
                actions[topic_name] = []

            action = RobotAction(
                timestamp_ns=message.log_time,
                publish_time_ns=message.publish_time,
                log_time_ns=message.log_time,
                values=[width_pct_to_droid_gripper(float(ros_message.data))],
                names=["value"],
            )

            actions[topic_name].append(action)

        except Exception as e:
            logger.error(f"Failed to extract gripper action from {topic_name}: {e}")

    def _handle_gripper_state(
        self,
        topic_name: str,
        message: Message,
        ros_message: Float32,
        robot_states: dict[str, list[RobotState]],
    ) -> None:
        """Handle gripper state message extraction."""
        try:
            if topic_name not in robot_states:
                robot_states[topic_name] = []

            robot_state = RobotState(
                timestamp_ns=message.log_time,
                publish_time_ns=message.publish_time,
                log_time_ns=message.log_time,
                names=["value"],
                values=[float(ros_message.data)],
            )

            robot_states[topic_name].append(robot_state)

        except Exception as e:
            logger.error(f"Failed to extract gripper state from {topic_name}: {e}")

    def _extract_metadata(self, reader: mcap.reader.McapReader) -> dict[str, Any]:
        """Extract original MCAP metadata."""
        metadata = {}

        try:
            for meta in reader.iter_metadata():
                metadata[meta.name] = dict(meta.metadata)

        except Exception as e:
            logger.warning(f"Failed to extract metadata: {e}")

        return metadata

    def _get_stats(self, states: list[RobotState] | list[RobotAction]) -> TopicStatistics:
        timestamps = [state.timestamp_ns for state in states]

        if not timestamps:
            raise ValueError("Cannot compute topic statistics for an empty message list")

        min_timestamp = min(timestamps)
        max_timestamp = max(timestamps)
        duration_ns = max_timestamp - min_timestamp
        duration_s = duration_ns / 1e9
        message_count = len(timestamps)
        average_frequency_hz = (message_count / duration_s) if duration_s > 0 else 0.0

        frequency_interval_in_ns = int(1e9 / average_frequency_hz) if average_frequency_hz > 0 else 0

        # gap is defined as twice the expected interval
        gap_ns = frequency_interval_in_ns * 2
        gaps = self._find_gaps(sorted(timestamps), gap_ns)

        return TopicStatistics(
            message_count=message_count,
            first_message_time_ns=min_timestamp,
            last_message_time_ns=max_timestamp,
            gaps=gaps,
            fps=average_frequency_hz,
        )

    def _get_video_stats(self, topic: str, video: CompressedVideoInfo, metadata: dict[str, Any]) -> TopicStatistics:
        # This is all quite unstable and depends on the metadata being written correctly
        video_stream_details_json = metadata["video_stream_details"]["data"]
        video_stream_details = json.loads(video_stream_details_json)
        topic_metadata = video_stream_details[topic]
        duration_ms = topic_metadata["duration_ms"]
        duration_ns = int(duration_ms * 1e6)
        fps = topic_metadata["frame_rate"]

        # Prefer capture-time bounds from the per-frame reversibility stamps so the video is
        # aligned on sensor capture time rather than the single video message's arrival time.
        frame_stamps = parse_reversibility(metadata).get(topic)
        if frame_stamps:
            first_message_time_ns = frame_stamps[0].capture_ns
            last_message_time_ns = frame_stamps[-1].capture_ns
        else:
            first_message_time_ns = video.timestamp_ns
            last_message_time_ns = video.timestamp_ns + duration_ns

        return TopicStatistics(
            message_count=1,
            first_message_time_ns=first_message_time_ns,
            last_message_time_ns=last_message_time_ns,
            # We can't calculate gaps here, since we only have a video, not the individual frames
            gaps=[],
            fps=fps,
        )

    def _find_gaps(self, timestamps: list[int], gap_ns: int) -> list[tuple[int, int]]:
        gaps: list[tuple[int, int]] = []
        for prev, curr in pairwise(timestamps):
            if curr - prev > gap_ns:
                gaps.append((prev, curr))
        return gaps
