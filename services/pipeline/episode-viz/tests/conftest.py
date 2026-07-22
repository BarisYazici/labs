"""Shared test fixtures: build small, schema-consistent synthetic MCAP files on the fly.

Both fixtures below write REAL MCAP files with REAL CDR/protobuf encoding (via
`mcap_ros2.writer.Writer` and `mcap.writer.Writer` + `foxglove.schemas.CompressedVideo`), using
field names and message shapes verified against the real ffmpeg_image_transport_msgs/FFMPEGPacket
`.msg` definition and against `data-processor`'s MCAPWriter output on real recorded bags -- see
`services/mcap_episode_reader.py`'s module docstring for what was verified where. This means the
camera-decode path (the FFMPEGPacket ROS2-CDR decode AND the foxglove.CompressedVideo protobuf
decode) is exercised on every test run, not only when a real bag happens to be available via an
env var.
"""

import json
from fractions import Fraction
from pathlib import Path

import av
import mcap.writer
import pytest
from foxglove.schemas import CompressedVideo, Timestamp
from mcap_ros2.writer import Writer as Ros2Writer

HEADER_TIME_MSGDEF = """
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
"""

JOINT_STATE_MSGDEF = (
    """
std_msgs/Header header
string[] name
float64[] position
float64[] velocity
float64[] effort
"""
    + HEADER_TIME_MSGDEF
)

# Field names/types verified against the real ffmpeg_image_transport_msgs/msg/FFMPEGPacket.msg
# (installed on this machine at .../share/ffmpeg_image_transport_msgs/msg/FFMPEGPacket.msg):
# std_msgs/Header header; int32 width; int32 height; string encoding; uint64 pts; uint8 flags;
# bool is_bigendian; uint8[] data.
FFMPEG_PACKET_MSGDEF = (
    """
std_msgs/Header header
int32 width
int32 height
string encoding
uint64 pts
uint8 flags
bool is_bigendian
uint8[] data
"""
    + HEADER_TIME_MSGDEF
)

# Field names/types verified against the real geometry_msgs/msg/WrenchStamped schema recorded
# in a real processed episode's MCAP (external_wrench_in_stiffness_frame channel):
# std_msgs/Header header; Wrench wrench { Vector3 force; Vector3 torque }.
WRENCH_STAMPED_MSGDEF = (
    """
std_msgs/Header header
geometry_msgs/Wrench wrench
================================================================================
MSG: geometry_msgs/Wrench
geometry_msgs/Vector3 force
geometry_msgs/Vector3 torque
================================================================================
MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z
"""
    + HEADER_TIME_MSGDEF
)

# Field names/types verified against the real geometry_msgs/msg/PoseStamped schema recorded in a
# real bag's `current_pose` channel: std_msgs/Header header; Pose pose { Point position;
# Quaternion orientation }.
POSE_STAMPED_MSGDEF = (
    """
std_msgs/Header header
geometry_msgs/Pose pose
================================================================================
MSG: geometry_msgs/Pose
geometry_msgs/Point position
geometry_msgs/Quaternion orientation
================================================================================
MSG: geometry_msgs/Point
float64 x
float64 y
float64 z
================================================================================
MSG: geometry_msgs/Quaternion
float64 x
float64 y
float64 z
float64 w
"""
    + HEADER_TIME_MSGDEF
)

JOINT_STATES_TOPIC = "/fr3/franka_robot_state_broadcaster/measured_joint_states"
TAU_EXT_TOPIC = "/fr3/franka_robot_state_broadcaster/external_joint_torques"
EXT_WRENCH_TOPIC = "/fr3/franka_robot_state_broadcaster/external_wrench_in_stiffness_frame"
EXT_WRENCH_BASE_TOPIC = "/fr3/franka_robot_state_broadcaster/external_wrench_in_base_frame"
CURRENT_POSE_TOPIC = "/fr3/franka_robot_state_broadcaster/current_pose"
GRIPPER_TOPIC = "/fr3/follower/gripper/joint_states"

RAW_CAMERA_TOPICS: dict[str, str] = {
    "wrist": "/wrist/zed_node/rgb/image_rect_color/ffmpeg",
    "exterior_1": "/exterior_1/zed_node/rgb/image_rect_color/ffmpeg",
    "exterior_2": "/exterior_2/zed_node/rgb/image_rect_color/ffmpeg",
}

# Processed-bag topic names per mcap_conversion_core.generate_output_topic_name (confirmed
# against real processed bags on this machine): ".../image_rect_color/ffmpeg" -> "...compressed_video".
PROCESSED_CAMERA_TOPICS: dict[str, str] = {
    "wrist": "/wrist/zed_node/rgb/compressed_video",
    "exterior_1": "/exterior_1/zed_node/rgb/compressed_video",
    "exterior_2": "/exterior_2/zed_node/rgb/compressed_video",
}

_AV_PKT_FLAG_KEY = 0x01
NUM_SAMPLES = 20
START_NS = 1_783_692_716_000_000_000

# The real `/fr3/follower/gripper/joint_states` topic carries ONE Robotiq 2F-85 knuckle
# angle in radians (0 = open, ~0.8 = closed; observed range 0.0-0.79 on this deployment),
# NOT a Franka Hand finger position in metres -- see docs/design/episode-replay-viewer.md
# "Gripper caveat". The fixture ramps a single joint 0.0 -> 0.79 rad across the samples so
# tests can pin the exact logged/converted magnitudes.
GRIPPER_ANGLES: list[float] = [round(0.79 * i / (NUM_SAMPLES - 1), 10) for i in range(NUM_SAMPLES)]

# Synthetic Cartesian external wrench in the stiffness frame (K_F_ext_hat_K): 6 components
# (force x/y/z in N, torque x/y/z in Nm), ramped deterministically per sample so tests can pin
# the exact logged/converted magnitudes -- distinct per component so a transposed axis or a
# force/torque swap would be caught.
EXT_WRENCH_VALUES: list[list[float]] = [
    [1.0 + 0.1 * i, -2.0 - 0.05 * i, 3.0 + 0.2 * i, 0.01 * i, -0.02 * i, 0.03 * i] for i in range(NUM_SAMPLES)
]

# Fixed 90deg-about-z orientation quaternion (x, y, z, w) for the synthetic `current_pose`
# stream: a known, non-trivial rotation so the ext_wrench_base derivation path (rotating K-frame
# axes into base-frame axes) can be pinned exactly. Rz(90deg) = [[0,-1,0],[1,0,0],[0,0,1]], i.e.
# [fx, fy, fz] -> [-fy, fx, fz] -- see test_derive_ext_wrench_base_matches_hand_rotation.
QUAT_90_ABOUT_Z: tuple[float, float, float, float] = (0.0, 0.0, 0.7071067811865476, 0.7071067811865476)

# Synthetic Cartesian external wrench in the BASE frame (O_F_ext_hat_K): distinct magnitudes
# from EXT_WRENCH_VALUES so a test reading the recorded-verbatim base-frame topic can't
# accidentally pass by reading the K-frame stream instead.
EXT_WRENCH_BASE_VALUES: list[list[float]] = [
    [10.0 + 0.1 * i, -20.0 - 0.05 * i, 30.0 + 0.2 * i, 0.1 * i, -0.2 * i, 0.3 * i] for i in range(NUM_SAMPLES)
]

# Enough frames to span more than one GOP (keyframe interval below) so the processed fixture has
# several keyframes and many inter frames -- exercising the per-frame Annex-B split, not a
# single-keyframe corner case.
NUM_VIDEO_FRAMES = 12
_VIDEO_GOP = 5
_VIDEO_W, _VIDEO_H = 64, 48
_VIDEO_FRAME_INTERVAL_NS = 33_000_000  # ~30 fps capture cadence


def encode_h264_annexb(num_frames: int = NUM_VIDEO_FRAMES) -> tuple[bytes, int]:
    """Encode `num_frames` synthetic frames into a real H.264 Annex-B elementary stream.

    Returns `(blob, packet_count)`. Uses libx264 with B-frames disabled and a fixed GOP so the
    encoder emits exactly one packet (access unit) per input frame -- mirroring the packet-copied
    ffmpeg_image_transport streams the real processed bags carry. This produces a genuine
    multi-frame stream to split, not a hand-forged NAL blob.
    """
    ctx = av.CodecContext.create("libx264", "w")
    ctx.width = _VIDEO_W
    ctx.height = _VIDEO_H
    ctx.pix_fmt = "yuv420p"
    ctx.time_base = Fraction(1, 30)
    ctx.options = {"bf": "0", "g": str(_VIDEO_GOP), "tune": "zerolatency"}

    blob = b""
    packet_count = 0
    for i in range(num_frames):
        frame = av.VideoFrame(_VIDEO_W, _VIDEO_H, "yuv420p")
        for plane in frame.planes:
            plane.update(bytes([(i * 11 + 7) % 256]) * plane.buffer_size)
        for packet in ctx.encode(frame):
            blob += bytes(packet)
            packet_count += 1
    for packet in ctx.encode(None):  # flush
        blob += bytes(packet)
        packet_count += 1
    return blob, packet_count


def _reversibility_metadata(topic_frame_counts: dict[str, int]) -> dict[str, str]:
    """Build the `reversibility_data` MCAP metadata record for the given per-topic frame counts.

    Mirrors data-processor's `metadata_manager._generate_reversibility_data` +
    `mcap_writer._write_metadata`: a per-topic map JSON-encoded under a single `data` field, with
    per-frame `ros_timestamp` capture stamps (monotonically increasing from START_NS).
    """
    frame_mappings: dict[str, dict] = {}
    for topic, frame_count in topic_frame_counts.items():
        frame_mappings[topic] = {
            "original_topic": topic.replace("/compressed_video", "/image_rect_color/ffmpeg"),
            "frame_count": frame_count,
            "timestamp_mapping": [
                {
                    "frame_index": i,
                    "mcap_timestamp": START_NS + i * _VIDEO_FRAME_INTERVAL_NS,
                    "ros_timestamp": {
                        "sec": (START_NS + i * _VIDEO_FRAME_INTERVAL_NS) // 1_000_000_000,
                        "nanosec": (START_NS + i * _VIDEO_FRAME_INTERVAL_NS) % 1_000_000_000,
                    },
                    "frame_id": "camera_optical_frame",
                }
                for i in range(frame_count)
            ],
        }
    return {"data": json.dumps(frame_mappings)}


def _header(stamp_ns: int) -> dict:
    return {
        "stamp": {"sec": stamp_ns // 1_000_000_000, "nanosec": stamp_ns % 1_000_000_000},
        "frame_id": "fr3_link0",
    }


def _pose_stamped_message(stamp_ns: int, quat: tuple[float, float, float, float] = QUAT_90_ABOUT_Z) -> dict:
    """A `current_pose` PoseStamped message; only the orientation quaternion matters for the
    ext_wrench_base derivation, so position is always the origin."""
    qx, qy, qz, qw = quat
    return {
        "header": _header(stamp_ns),
        "pose": {
            "position": {"x": 0.0, "y": 0.0, "z": 0.0},
            "orientation": {"x": qx, "y": qy, "z": qz, "w": qw},
        },
    }


def _wrench_stamped_message(stamp_ns: int, values: list[float]) -> dict:
    force, torque = values[:3], values[3:]
    return {
        "header": _header(stamp_ns),
        "wrench": {
            "force": {"x": force[0], "y": force[1], "z": force[2]},
            "torque": {"x": torque[0], "y": torque[1], "z": torque[2]},
        },
    }


def build_raw_episode_mcap(
    path: Path,
    *,
    write_current_pose: bool = True,
    write_ext_wrench_base: bool = False,
) -> Path:
    """Build a synthetic RAW episode MCAP: JointState (CDR) + FFMPEGPacket (CDR) topics.

    Mirrors what the fr3_station recorder actually writes: per-frame FFMPEGPacket messages,
    the first of each camera's stream flagged as a keyframe (AV_PKT_FLAG_KEY), 7-DOF joint
    states/torques, and a single-value gripper series.

    `write_current_pose` (default True, matching every real bag) adds a `current_pose`
    PoseStamped stream at a fixed 90deg-about-z orientation (QUAT_90_ABOUT_Z). `write_ext_wrench_base`
    (default False -- absent from every bag recorded before this change) adds the recorded
    base-frame wrench topic with known EXT_WRENCH_BASE_VALUES.
    """
    with open(path, "wb") as f:
        writer = Ros2Writer(f)
        joint_schema = writer.register_msgdef("sensor_msgs/msg/JointState", JOINT_STATE_MSGDEF)
        ffmpeg_schema = writer.register_msgdef("ffmpeg_image_transport_msgs/msg/FFMPEGPacket", FFMPEG_PACKET_MSGDEF)
        wrench_schema = writer.register_msgdef("geometry_msgs/msg/WrenchStamped", WRENCH_STAMPED_MSGDEF)
        pose_schema = writer.register_msgdef("geometry_msgs/msg/PoseStamped", POSE_STAMPED_MSGDEF)

        for i in range(NUM_SAMPLES):
            stamp_ns = START_NS + i * 10_000_000
            writer.write_message(
                topic=JOINT_STATES_TOPIC,
                schema=joint_schema,
                message={
                    "header": _header(stamp_ns),
                    "name": [f"fr3_joint{j}" for j in range(1, 8)],
                    "position": [0.1 * j + 0.001 * i for j in range(7)],
                    "velocity": [0.0] * 7,
                    "effort": [0.0] * 7,
                },
                log_time=stamp_ns,
                publish_time=stamp_ns,
            )
            writer.write_message(
                topic=TAU_EXT_TOPIC,
                schema=joint_schema,
                message={
                    "header": _header(stamp_ns),
                    "name": [f"fr3_joint{j}" for j in range(1, 8)],
                    # The real franka_robot_state_broadcaster only fills `.effort` on this
                    # JointState; `.position`/`.velocity` are always zero -- mirror that so the
                    # fixture would have caught the reader's position/effort bug.
                    "position": [0.0] * 7,
                    "velocity": [0.0] * 7,
                    "effort": [0.01 * j + 0.0001 * i for j in range(7)],
                },
                log_time=stamp_ns,
                publish_time=stamp_ns,
            )
            writer.write_message(
                topic=EXT_WRENCH_TOPIC,
                schema=wrench_schema,
                message=_wrench_stamped_message(stamp_ns, EXT_WRENCH_VALUES[i]),
                log_time=stamp_ns,
                publish_time=stamp_ns,
            )
            if write_ext_wrench_base:
                writer.write_message(
                    topic=EXT_WRENCH_BASE_TOPIC,
                    schema=wrench_schema,
                    message=_wrench_stamped_message(stamp_ns, EXT_WRENCH_BASE_VALUES[i]),
                    log_time=stamp_ns,
                    publish_time=stamp_ns,
                )
            if write_current_pose:
                writer.write_message(
                    topic=CURRENT_POSE_TOPIC,
                    schema=pose_schema,
                    message=_pose_stamped_message(stamp_ns),
                    log_time=stamp_ns,
                    publish_time=stamp_ns,
                )
            writer.write_message(
                topic=GRIPPER_TOPIC,
                schema=joint_schema,
                message={
                    "header": _header(stamp_ns),
                    "name": ["robotiq_85_left_knuckle_joint"],
                    "position": [GRIPPER_ANGLES[i]],
                    "velocity": [0.0],
                    "effort": [0.0],
                },
                log_time=stamp_ns,
                publish_time=stamp_ns,
            )

        for topic in RAW_CAMERA_TOPICS.values():
            for i in range(NUM_SAMPLES):
                stamp_ns = START_NS + i * 33_000_000
                flags = _AV_PKT_FLAG_KEY if i == 0 else 0
                writer.write_message(
                    topic=topic,
                    schema=ffmpeg_schema,
                    message={
                        "header": _header(stamp_ns),
                        "width": 640,
                        "height": 360,
                        "encoding": "libx264",
                        "pts": i,
                        "flags": flags,
                        "is_bigendian": False,
                        "data": bytes([0x00, 0x00, 0x00, 0x01, 0x65]) + bytes([i % 256]) * 32,
                    },
                    log_time=stamp_ns,
                    publish_time=stamp_ns,
                )

        writer.finish()

    return path


def build_processed_episode_mcap(
    path: Path,
    *,
    video_format: str = "h264",
    reversibility_frame_count: int | None = None,
    write_reversibility: bool = True,
    write_current_pose: bool = True,
    write_ext_wrench_base: bool = False,
) -> Path:
    """Build a synthetic PROCESSED episode MCAP: JointState (CDR) + CompressedVideo (protobuf).

    Mirrors `data-processor`'s MCAPWriter._write_video_topics: robot-state topics are preserved
    verbatim (same topic names/schema as the raw bag), and each camera topic gets exactly ONE
    `foxglove.CompressedVideo` message (protobuf) covering the whole encoded stream, timestamped
    with the first frame's capture time via the `timestamp` field (the processed-bag equivalent of
    `header.stamp`). The video payload is a REAL multi-frame H.264 Annex-B stream (see
    `encode_h264_annexb`) so the reader's per-frame split path runs against genuine encoded data.

    A `reversibility_data` metadata record carries the per-frame capture stamps (as real bags do).

    `video_format` defaults to "h264" (the packet-copied FFMPEGPacket path, which is 100% of real
    bags on this deployment). Pass "av01" to build a bag the reader rejects with
    `NotImplementedError` (no AV1 bag exists to validate an OBU splitter). `reversibility_frame_count`
    overrides the stamp count (defaults to the true frame count) to exercise the fail-loud
    frame/stamp mismatch path; `write_reversibility=False` omits the record entirely.

    `write_current_pose` (default True, matching every real bag) adds a `current_pose`
    PoseStamped stream at a fixed 90deg-about-z orientation (QUAT_90_ABOUT_Z), so the default
    fixture exercises the ext_wrench_base DERIVATION fallback path. `write_ext_wrench_base`
    (default False -- absent from every bag recorded before this change) adds the recorded
    base-frame wrench topic with known EXT_WRENCH_BASE_VALUES, exercising the verbatim path.
    """
    video_blob, video_frame_count = encode_h264_annexb()
    rev_count = video_frame_count if reversibility_frame_count is None else reversibility_frame_count

    with open(path, "wb") as f:
        ros2_writer = Ros2Writer(f)
        joint_schema = ros2_writer.register_msgdef("sensor_msgs/msg/JointState", JOINT_STATE_MSGDEF)
        wrench_schema = ros2_writer.register_msgdef("geometry_msgs/msg/WrenchStamped", WRENCH_STAMPED_MSGDEF)
        pose_schema = ros2_writer.register_msgdef("geometry_msgs/msg/PoseStamped", POSE_STAMPED_MSGDEF)

        for i in range(NUM_SAMPLES):
            stamp_ns = START_NS + i * 10_000_000
            ros2_writer.write_message(
                topic=JOINT_STATES_TOPIC,
                schema=joint_schema,
                message={
                    "header": _header(stamp_ns),
                    "name": [f"fr3_joint{j}" for j in range(1, 8)],
                    "position": [0.1 * j + 0.001 * i for j in range(7)],
                    "velocity": [0.0] * 7,
                    "effort": [0.0] * 7,
                },
                log_time=stamp_ns,
                publish_time=stamp_ns,
            )
            ros2_writer.write_message(
                topic=TAU_EXT_TOPIC,
                schema=joint_schema,
                message={
                    "header": _header(stamp_ns),
                    "name": [f"fr3_joint{j}" for j in range(1, 8)],
                    # See build_raw_episode_mcap: the real broadcaster only fills `.effort`.
                    "position": [0.0] * 7,
                    "velocity": [0.0] * 7,
                    "effort": [0.01 * j + 0.0001 * i for j in range(7)],
                },
                log_time=stamp_ns,
                publish_time=stamp_ns,
            )
            ros2_writer.write_message(
                topic=EXT_WRENCH_TOPIC,
                schema=wrench_schema,
                message=_wrench_stamped_message(stamp_ns, EXT_WRENCH_VALUES[i]),
                log_time=stamp_ns,
                publish_time=stamp_ns,
            )
            if write_ext_wrench_base:
                ros2_writer.write_message(
                    topic=EXT_WRENCH_BASE_TOPIC,
                    schema=wrench_schema,
                    message=_wrench_stamped_message(stamp_ns, EXT_WRENCH_BASE_VALUES[i]),
                    log_time=stamp_ns,
                    publish_time=stamp_ns,
                )
            if write_current_pose:
                ros2_writer.write_message(
                    topic=CURRENT_POSE_TOPIC,
                    schema=pose_schema,
                    message=_pose_stamped_message(stamp_ns),
                    log_time=stamp_ns,
                    publish_time=stamp_ns,
                )
            ros2_writer.write_message(
                topic=GRIPPER_TOPIC,
                schema=joint_schema,
                message={
                    "header": _header(stamp_ns),
                    "name": ["robotiq_85_left_knuckle_joint"],
                    "position": [GRIPPER_ANGLES[i]],
                    "velocity": [0.0],
                    "effort": [0.0],
                },
                log_time=stamp_ns,
                publish_time=stamp_ns,
            )
        # mcap_ros2's Writer owns the file's MCAP writer internally and finishes it on
        # writer.finish(); grab the underlying mcap.writer.Writer before finishing so we can add
        # the protobuf channels/messages to the SAME file, matching how a real processed bag
        # carries both CDR (robot state) and protobuf (video) channels side by side.
        raw_writer: mcap.writer.Writer = ros2_writer._writer  # noqa: SLF001

        compressed_video_schema = CompressedVideo.get_schema()
        schema_id = raw_writer.register_schema(
            name=compressed_video_schema.name,
            encoding=compressed_video_schema.encoding,
            data=compressed_video_schema.data,
        )
        for camera_key, topic in PROCESSED_CAMERA_TOPICS.items():
            first_stamp_ns = START_NS
            message = CompressedVideo(
                timestamp=Timestamp(first_stamp_ns // 1_000_000_000, first_stamp_ns % 1_000_000_000),
                frame_id=f"{camera_key}_left_camera_optical_frame",
                data=video_blob,
                format=video_format,
            )
            channel_id = raw_writer.register_channel(topic=topic, message_encoding="protobuf", schema_id=schema_id)
            raw_writer.add_message(
                channel_id=channel_id,
                log_time=first_stamp_ns,
                data=message.encode(),
                publish_time=first_stamp_ns,
            )

        if write_reversibility:
            raw_writer.add_metadata(
                "reversibility_data",
                _reversibility_metadata({topic: rev_count for topic in PROCESSED_CAMERA_TOPICS.values()}),
            )

        ros2_writer.finish()

    return path


@pytest.fixture
def raw_episode_mcap(tmp_path: Path) -> Path:
    """A synthetic, schema-consistent raw episode MCAP (FFMPEGPacket camera path)."""
    return build_raw_episode_mcap(tmp_path / "raw_episode.mcap")


@pytest.fixture
def processed_episode_mcap(tmp_path: Path) -> Path:
    """A synthetic processed episode MCAP: real multi-frame H.264 CompressedVideo + reversibility."""
    return build_processed_episode_mcap(tmp_path / "processed_episode.mcap")


@pytest.fixture
def processed_episode_mcap_av1(tmp_path: Path) -> Path:
    """A processed episode MCAP tagged format='av01' -- the reader rejects it (NotImplementedError)."""
    return build_processed_episode_mcap(tmp_path / "processed_episode_av1.mcap", video_format="av01")


@pytest.fixture
def processed_episode_mcap_with_base_wrench(tmp_path: Path) -> Path:
    """A processed episode MCAP that ALSO carries the recorded base-frame wrench topic (+
    current_pose), so ext_wrench_base should come straight from EXT_WRENCH_BASE_VALUES verbatim
    -- never derived, even though current_pose is present too."""
    return build_processed_episode_mcap(
        tmp_path / "processed_episode_base_wrench.mcap", write_ext_wrench_base=True
    )


@pytest.fixture
def processed_episode_mcap_no_pose_no_base(tmp_path: Path) -> Path:
    """A processed episode MCAP with NEITHER the base-frame wrench topic NOR current_pose --
    ext_wrench_base has no source and must come back empty."""
    return build_processed_episode_mcap(
        tmp_path / "processed_episode_no_pose_no_base.mcap", write_current_pose=False
    )
