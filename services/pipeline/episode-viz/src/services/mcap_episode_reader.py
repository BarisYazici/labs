"""Extract episode data (robot state + camera packets) from a recorded or processed MCAP.

Reads `header.stamp` (ROS capture time) -- or, for `foxglove.CompressedVideo`, its `timestamp`
field, the processed-bag equivalent -- never `log_time` (MCAP arrival time), matching the
dataset-builder's capture-time alignment policy.

Handles both bag flavors, detected per-channel from the schema (see `models.episode_data`):

* Raw episodes: camera topics carry `ffmpeg_image_transport_msgs/msg/FFMPEGPacket` (ROS 2 CDR),
  one message per encoded H.264 frame. `codec` is always "h264".
* Processed episodes: camera topics are renamed to `.../compressed_video` and carry
  `foxglove.CompressedVideo` (protobuf) -- see `data-processor/src/services/mcap_writer.py`'s
  `_write_video_topics`, which writes exactly ONE message per topic containing the entire
  encoded stream, timestamped with the first frame's capture time. `codec` is derived from the
  message's own `format` field ("h264" if data-processor packet-copied an already-encoded
  FFMPEGPacket stream without re-encoding, "av1" if it re-encoded raw `sensor_msgs/Image` frames
  via libsvtav1) -- NOT assumed from the bag flavor alone, since both outcomes are real and
  observed on this deployment (every processed bag recorded so far is packet-copied "h264",
  because the ZED cameras publish pre-encoded FFMPEGPacket; "av1" would only occur for a
  (currently unused-in-practice) raw-Image camera source).

  That single whole-stream message is *expanded back into per-frame packets* here: the H.264
  Annex-B blob is split into access units (`h264_annexb.split_annexb_access_units`, byte-exact)
  and each frame is paired with its capture stamp from the MCAP `reversibility_data` metadata
  record (`reversibility.parse_reversibility_capture_ns`, `header.stamp` basis, never log_time).
  If the split frame count and the reversibility stamp count for a topic disagree we raise --
  no silent misalignment (this repo's strict clock/alignment policy). AV1 processed streams are
  not yet expandable (no such bag exists on this deployment to validate an OBU splitter against),
  so they raise `NotImplementedError` rather than guess.

Camera packets are kept byte-for-byte (no decode/re-encode): this is a raw extraction layer,
not a transcoder.

External wrench, K-frame vs base-frame
---------------------------------------
`ext_wrench` is libfranka's `K_F_ext_hat_K` (external wrench on the stiffness frame K,
expressed in K's own axes), recorded verbatim from EXT_WRENCH_TOPIC. `ext_wrench_base` is the
SAME physical wrench expressed in BASE frame axes instead (libfranka's `O_F_ext_hat_K`):
* Episodes recorded after EXT_WRENCH_BASE_TOPIC was added to the recorder config carry it
  directly -- used verbatim.
* Older episodes lack that topic, so it is DERIVED here: each K-frame sample is rotated by the
  nearest-in-time `current_pose` (O_T_EE) orientation quaternion. This assumes EE_T_K = identity
  (stiffness frame coincides with the end-effector frame -- true unless libfranka's `setK`/
  `setEE` is called with a non-identity offset, which nothing in this deployment does). See
  `_derive_ext_wrench_base` for the exact math.
"""

from pathlib import Path

import mcap.reader
import numpy as np
from mcap_protobuf.decoder import DecoderFactory as ProtobufDecoderFactory
from mcap_ros2.decoder import DecoderFactory as Ros2DecoderFactory

from models.episode_data import EpisodeData, TimedSeries, VideoPacketStream
from services.h264_annexb import split_annexb_access_units
from services.reversibility import parse_reversibility_capture_ns

# Topic names per deployments/fr3_droid/config_data_recorder.yml, confirmed against a real
# recorded bag's mcap/metadata.yaml. Unlike camera topics, these are untouched by data-processor
# (see MCAPWriter._write_preserved_topics) so the same names apply to raw AND processed bags.
JOINT_STATES_TOPIC = "/fr3/franka_robot_state_broadcaster/measured_joint_states"
TAU_EXT_TOPIC = "/fr3/franka_robot_state_broadcaster/external_joint_torques"
EXT_WRENCH_TOPIC = "/fr3/franka_robot_state_broadcaster/external_wrench_in_stiffness_frame"
# Same physical wrench as EXT_WRENCH_TOPIC (libfranka K_F_ext_hat_K), expressed in BASE frame
# axes instead (O_F_ext_hat_K). Added to the recorder config alongside EXT_WRENCH_TOPIC going
# forward; EXISTING episodes recorded before that change lack this topic entirely, so
# `read_episode` falls back to deriving it -- see `_derive_ext_wrench_base` below.
EXT_WRENCH_BASE_TOPIC = "/fr3/franka_robot_state_broadcaster/external_wrench_in_base_frame"
# Measured end-effector pose (O_T_EE), used ONLY for its orientation quaternion, to rotate
# EXT_WRENCH_TOPIC samples into base-frame axes when EXT_WRENCH_BASE_TOPIC is absent. Already
# present in every existing recorded bag (same recorder config line as the other robot-state
# topics), same ~1kHz clock as the wrench topics.
CURRENT_POSE_TOPIC = "/fr3/franka_robot_state_broadcaster/current_pose"
GRIPPER_TOPIC = "/fr3/follower/gripper/joint_states"

# Camera identity is matched by this substring rather than a fixed topic string, since
# data-processor renames the topic itself when repackaging/re-encoding
# (".../image_rect_color/ffmpeg" -> ".../compressed_video"; see
# mcap_conversion_core.generate_output_topic_name). The camera name segment survives both forms.
CAMERA_KEYS: tuple[str, ...] = ("wrist", "exterior_1", "exterior_2")

_FFMPEG_PACKET_SCHEMA = "ffmpeg_image_transport_msgs/msg/FFMPEGPacket"
_COMPRESSED_VIDEO_SCHEMA = "foxglove.CompressedVideo"

# ffmpeg_image_transport copies the encoder's AVPacket flags verbatim, so bit 0 marks a
# keyframe (IDR) packet -- see AV_PKT_FLAG_KEY.
_AV_PKT_FLAG_KEY = 0x0001


def _camera_key_for_topic(topic: str) -> str | None:
    """Return which of CAMERA_KEYS this topic belongs to, or None if it's not a camera topic."""
    for key in CAMERA_KEYS:
        if f"/{key}/" in topic:
            return key
    return None


def _stamp_ns_from_ros_header(header_stamp: object) -> int:
    """Convert a ROS Time-like `header.stamp` (sec/nanosec) into an integer nanosecond count."""
    return int(header_stamp.sec) * 1_000_000_000 + int(header_stamp.nanosec)  # type: ignore[attr-defined]


def _quat_to_rotmat(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Unit quaternion (x, y, z, w) -> 3x3 rotation matrix (standard closed-form conversion)."""
    norm_sq = qx * qx + qy * qy + qz * qz + qw * qw
    if norm_sq < 1e-12:
        raise ValueError(f"degenerate (near-zero-norm) quaternion: ({qx}, {qy}, {qz}, {qw})")
    s = 2.0 / norm_sq
    xx, yy, zz = qx * qx * s, qy * qy * s, qz * qz * s
    xy, xz, yz = qx * qy * s, qx * qz * s, qy * qz * s
    wx, wy, wz = qw * qx * s, qw * qy * s, qw * qz * s
    return np.array(
        [
            [1.0 - (yy + zz), xy - wz, xz + wy],
            [xy + wz, 1.0 - (xx + zz), yz - wx],
            [xz - wy, yz + wx, 1.0 - (xx + yy)],
        ]
    )


def _derive_ext_wrench_base(
    ext_wrench_samples: list[tuple[int, list[float]]],
    current_pose_samples: list[tuple[int, tuple[float, float, float, float]]],
) -> list[tuple[int, list[float]]]:
    """Derive the base-frame external wrench from K-frame samples + measured EE orientation.

    For each K-frame wrench sample (force_K, torque_K), finds the nearest-in-time
    `current_pose` orientation quaternion (O_R_EE) via `np.searchsorted` -- both streams run at
    ~1 kHz on the same clock, so nearest-neighbor matching is tight -- and rotates the wrench's
    expression axes into the base frame:

        force_O  = R @ force_K
        torque_O = R @ torque_K

    This is a PURE ROTATION of the axes the wrench components are expressed in (libfranka's
    K_F_ext_hat_K -> O_F_ext_hat_K relationship): same application point, same physical wrench,
    NO lever-arm/moment-transfer term. It assumes O_R_EE == O_R_K, i.e. EE_T_K = identity (the
    stiffness frame K coincides with the end-effector frame) -- true unless something explicitly
    calls libfranka's setK/setEE with a non-identity offset, which nothing in this repo does
    (verified: no setK/setEE/EE_T_K/NE_T_EE configuration anywhere in the deployment or
    franka-ros2 patches).

    Returns samples aligned 1:1 with `ext_wrench_samples` (same stamps, same order).
    """
    if not ext_wrench_samples or not current_pose_samples:
        return []

    pose_stamps_ns = np.asarray([stamp for stamp, _quat in current_pose_samples], dtype=np.int64)
    pose_quats = [quat for _stamp, quat in current_pose_samples]

    out: list[tuple[int, list[float]]] = []
    for stamp_ns, values in ext_wrench_samples:
        idx = int(np.searchsorted(pose_stamps_ns, stamp_ns))
        idx = min(idx, len(pose_stamps_ns) - 1)
        if idx > 0 and abs(int(pose_stamps_ns[idx - 1]) - stamp_ns) <= abs(int(pose_stamps_ns[idx]) - stamp_ns):
            idx -= 1

        qx, qy, qz, qw = pose_quats[idx]
        rot = _quat_to_rotmat(qx, qy, qz, qw)

        force_k = np.asarray(values[:3], dtype=np.float64)
        torque_k = np.asarray(values[3:], dtype=np.float64)
        force_o = rot @ force_k
        torque_o = rot @ torque_k

        out.append((stamp_ns, [float(v) for v in (*force_o, *torque_o)]))

    return out


def _codec_from_foxglove_format(video_format: str) -> str:
    """Map a `foxglove.CompressedVideo.format` string to our `codec` field.

    data-processor emits "h264" (packet-copied FFMPEGPacket, no re-encode -- see
    ffmpeg_packet_repackager.py) or "av01" (libsvtav1 re-encode of raw sensor_msgs/Image -- see
    MCAPWriter._write_video_topics). Anything else is unexpected and a correctness concern, so
    we fail loudly rather than silently mislabeling the stream.
    """
    normalized = video_format.lower()
    if normalized == "h264":
        return "h264"
    if normalized in ("av1", "av01"):
        return "av1"
    raise ValueError(f"Unsupported foxglove.CompressedVideo format: {video_format!r}")


def _expand_compressed_video(
    codec: str, blob: bytes, topic: str, capture_ns_by_topic: dict[str, list[int]]
) -> list[tuple[int, bytes, bool]]:
    """Expand one whole-stream `foxglove.CompressedVideo` blob into per-frame samples.

    Splits the encoded stream into per-frame access units (byte-for-byte) and pairs each with
    its capture stamp from `reversibility_data`. Returns `(stamp_ns, packet_bytes, is_keyframe)`
    per frame, in stream/frame-index order.

    Fails loud rather than silently misaligning:
    * `NotImplementedError` for non-h264 codecs (no AV1 processed bag exists on this deployment
      to validate a per-frame OBU splitter, so we refuse to guess),
    * `ValueError` if the topic has no reversibility stamps, or if the split frame count and the
      stamp count disagree.
    """
    if codec != "h264":
        raise NotImplementedError(
            f"per-frame expansion of a {codec!r} processed video stream is not implemented "
            f"(no {codec!r} bag exists on this deployment to validate a splitter against); topic {topic!r}"
        )

    frames = split_annexb_access_units(blob)
    stamps_ns = capture_ns_by_topic.get(topic)
    if stamps_ns is None:
        raise ValueError(
            f"processed video topic {topic!r} has no reversibility_data capture stamps; "
            f"cannot assign per-frame capture times (refusing to fall back to log_time)"
        )
    if len(frames) != len(stamps_ns):
        raise ValueError(
            f"frame/stamp count mismatch for {topic!r}: split {len(frames)} H.264 access units "
            f"but reversibility_data has {len(stamps_ns)} capture stamps -- refusing to misalign"
        )

    return [(stamp_ns, packet, is_keyframe) for stamp_ns, (packet, is_keyframe) in zip(stamps_ns, frames, strict=True)]


def read_episode(mcap_path: Path) -> EpisodeData:
    """Read one episode MCAP (raw or processed) and extract robot-state and camera data.

    Args:
        mcap_path: Path to the episode's .mcap file.

    Returns:
        EpisodeData with joint_states/tau_ext/ext_wrench/ext_wrench_base/gripper timed series
        (capture-time stamped) and per-camera packet streams (codec detected per channel).
        `gripper` is None if the bag has no gripper samples. `ext_wrench_base` comes straight
        from EXT_WRENCH_BASE_TOPIC when the bag has it, else is derived (see
        `_derive_ext_wrench_base`), else is empty.
    """
    joint_states_samples: list[tuple[int, list[float]]] = []
    tau_ext_samples: list[tuple[int, list[float]]] = []
    ext_wrench_samples: list[tuple[int, list[float]]] = []
    ext_wrench_base_samples: list[tuple[int, list[float]]] = []
    current_pose_samples: list[tuple[int, tuple[float, float, float, float]]] = []
    gripper_samples: list[tuple[int, list[float]]] = []
    camera_samples: dict[str, list[tuple[int, bytes, bool]]] = {key: [] for key in CAMERA_KEYS}
    camera_topics: dict[str, str] = {}
    camera_codecs: dict[str, str] = {}

    with open(mcap_path, "rb") as f:
        reader = mcap.reader.make_reader(
            f, decoder_factories=[Ros2DecoderFactory(), ProtobufDecoderFactory()]
        )

        # Discover which camera topic name (raw ".../ffmpeg" vs processed ".../compressed_video")
        # is actually present in this bag before decoding, so we can restrict
        # iter_decoded_messages to exactly the topics we need (avoids DecoderNotFoundError on
        # unrelated schemas present in a bag, e.g. /tf, /rosout).
        summary = reader.get_summary()
        if summary is None:
            raise ValueError(f"MCAP file has no summary/index: {mcap_path}")

        # Per-frame capture stamps for the processed-bag whole-stream video messages live in a
        # `reversibility_data` MCAP metadata record (data-processor writes it; see reversibility.py).
        # Keyed by the processed video topic, so we can look them up by channel.topic below.
        metadata: dict[str, dict] = {record.name: dict(record.metadata) for record in reader.iter_metadata()}
        capture_ns_by_topic = parse_reversibility_capture_ns(metadata)

        wanted_topics: set[str] = {
            JOINT_STATES_TOPIC,
            TAU_EXT_TOPIC,
            EXT_WRENCH_TOPIC,
            EXT_WRENCH_BASE_TOPIC,
            CURRENT_POSE_TOPIC,
            GRIPPER_TOPIC,
        }
        for channel in summary.channels.values():
            camera_key = _camera_key_for_topic(channel.topic)
            if camera_key is None:
                continue
            schema = summary.schemas.get(channel.schema_id)
            if schema is not None and schema.name in (_FFMPEG_PACKET_SCHEMA, _COMPRESSED_VIDEO_SCHEMA):
                camera_topics[camera_key] = channel.topic
                wanted_topics.add(channel.topic)

        for schema, channel, _message, ros_message in reader.iter_decoded_messages(topics=wanted_topics):
            topic = channel.topic

            if topic == JOINT_STATES_TOPIC:
                stamp_ns = _stamp_ns_from_ros_header(ros_message.header.stamp)
                joint_states_samples.append((stamp_ns, list(ros_message.position)))
                continue
            if topic == TAU_EXT_TOPIC:
                stamp_ns = _stamp_ns_from_ros_header(ros_message.header.stamp)
                tau_ext_samples.append((stamp_ns, list(ros_message.effort)))
                continue
            if topic == EXT_WRENCH_TOPIC:
                stamp_ns = _stamp_ns_from_ros_header(ros_message.header.stamp)
                wrench = ros_message.wrench
                ext_wrench_samples.append(
                    (
                        stamp_ns,
                        [
                            wrench.force.x,
                            wrench.force.y,
                            wrench.force.z,
                            wrench.torque.x,
                            wrench.torque.y,
                            wrench.torque.z,
                        ],
                    )
                )
                continue
            if topic == EXT_WRENCH_BASE_TOPIC:
                stamp_ns = _stamp_ns_from_ros_header(ros_message.header.stamp)
                wrench = ros_message.wrench
                ext_wrench_base_samples.append(
                    (
                        stamp_ns,
                        [
                            wrench.force.x,
                            wrench.force.y,
                            wrench.force.z,
                            wrench.torque.x,
                            wrench.torque.y,
                            wrench.torque.z,
                        ],
                    )
                )
                continue
            if topic == CURRENT_POSE_TOPIC:
                stamp_ns = _stamp_ns_from_ros_header(ros_message.header.stamp)
                orientation = ros_message.pose.orientation
                current_pose_samples.append(
                    (stamp_ns, (orientation.x, orientation.y, orientation.z, orientation.w))
                )
                continue
            if topic == GRIPPER_TOPIC:
                stamp_ns = _stamp_ns_from_ros_header(ros_message.header.stamp)
                gripper_samples.append((stamp_ns, list(ros_message.position)))
                continue

            camera_key = _camera_key_for_topic(topic)
            if camera_key is None:
                continue

            if schema is not None and schema.name == _FFMPEG_PACKET_SCHEMA:
                stamp_ns = _stamp_ns_from_ros_header(ros_message.header.stamp)
                is_keyframe = bool(int(ros_message.flags) & _AV_PKT_FLAG_KEY)
                camera_codecs[camera_key] = "h264"
                camera_samples[camera_key].append((stamp_ns, bytes(ros_message.data), is_keyframe))
            elif schema is not None and schema.name == _COMPRESSED_VIDEO_SCHEMA:
                # Each CompressedVideo message covers the WHOLE recorded stream for its topic (one
                # message per topic -- see MCAPWriter._write_video_topics). Expand it into per-frame
                # packets so downstream gets one sample per frame with a per-frame capture stamp.
                codec = _codec_from_foxglove_format(ros_message.format)
                camera_codecs[camera_key] = codec
                camera_samples[camera_key].extend(
                    _expand_compressed_video(codec, bytes(ros_message.data), topic, capture_ns_by_topic)
                )

    joint_states_samples.sort(key=lambda sample: sample[0])
    tau_ext_samples.sort(key=lambda sample: sample[0])
    ext_wrench_samples.sort(key=lambda sample: sample[0])
    ext_wrench_base_samples.sort(key=lambda sample: sample[0])
    current_pose_samples.sort(key=lambda sample: sample[0])
    gripper_samples.sort(key=lambda sample: sample[0])

    # ext_wrench_base: prefer the recorded base-frame topic verbatim; fall back to deriving it
    # from the K-frame wrench + current_pose orientation for episodes recorded before
    # EXT_WRENCH_BASE_TOPIC was added to the recorder config. See `_derive_ext_wrench_base`.
    if ext_wrench_base_samples:
        ext_wrench_base_result = ext_wrench_base_samples
    elif ext_wrench_samples and current_pose_samples:
        ext_wrench_base_result = _derive_ext_wrench_base(ext_wrench_samples, current_pose_samples)
    else:
        ext_wrench_base_result = []

    cameras: dict[str, VideoPacketStream] = {}
    for camera_key in CAMERA_KEYS:
        samples = sorted(camera_samples[camera_key], key=lambda sample: sample[0])
        cameras[camera_key] = VideoPacketStream(
            topic=camera_topics.get(camera_key, ""),
            codec=camera_codecs.get(camera_key, "h264"),
            stamps_ns=[stamp for stamp, _packet, _keyframe in samples],
            packets=[packet for _stamp, packet, _keyframe in samples],
            keyframe_flags=[keyframe for _stamp, _packet, keyframe in samples],
        )

    return EpisodeData(
        joint_states=TimedSeries(
            stamps_ns=[stamp for stamp, _values in joint_states_samples],
            values=[values for _stamp, values in joint_states_samples],
        ),
        tau_ext=TimedSeries(
            stamps_ns=[stamp for stamp, _values in tau_ext_samples],
            values=[values for _stamp, values in tau_ext_samples],
        ),
        ext_wrench=TimedSeries(
            stamps_ns=[stamp for stamp, _values in ext_wrench_samples],
            values=[values for _stamp, values in ext_wrench_samples],
        ),
        ext_wrench_base=TimedSeries(
            stamps_ns=[stamp for stamp, _values in ext_wrench_base_result],
            values=[values for _stamp, values in ext_wrench_base_result],
        ),
        gripper=TimedSeries(
            stamps_ns=[stamp for stamp, _values in gripper_samples],
            values=[values for _stamp, values in gripper_samples],
        )
        if gripper_samples
        else None,
        cameras=cameras,
    )
