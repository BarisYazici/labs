"""Dataclasses for raw episode data extracted from a recorded MCAP file."""

from dataclasses import dataclass


@dataclass
class TimedSeries:
    """A capture-time-stamped scalar/vector series (e.g. joint states, tau_ext, gripper)."""

    stamps_ns: list[int]  # header.stamp capture time, nanoseconds since epoch
    values: list[list[float]]  # per-sample vector (7 joints, or 2 fingers)


@dataclass
class VideoPacketStream:
    """A capture-time-stamped stream of encoded video packets, byte-for-byte from the bag.

    Two bag flavors are supported (see `mcap_episode_reader.read_episode`):

    * Raw episodes: `ffmpeg_image_transport_msgs/msg/FFMPEGPacket`, one message per encoded
      frame, `codec == "h264"`.
    * Processed episodes: `foxglove.CompressedVideo` (protobuf), one message per topic
      containing the entire encoded stream, `codec` is `"h264"` or `"av1"` depending on
      whether data-processor packet-copied the original H.264 stream or re-encoded it.
    """

    topic: str
    codec: str  # "h264" or "av1"
    stamps_ns: list[int]
    packets: list[bytes]  # encoded samples, byte-for-byte
    keyframe_flags: list[bool]


@dataclass
class EpisodeData:
    """All raw data extracted from one recorded episode MCAP."""

    joint_states: TimedSeries  # measured_joint_states, 7 values
    tau_ext: TimedSeries  # external_joint_torques, 7 values
    ext_wrench: TimedSeries  # external_wrench_in_stiffness_frame (K_F_ext_hat_K), 6 values:
    # force x/y/z (N), torque x/y/z (Nm), Cartesian external wrench in the stiffness frame
    ext_wrench_base: TimedSeries  # external wrench (same physical wrench as `ext_wrench`)
    # expressed in BASE frame axes (O_F_ext_hat_K), 6 values: force x/y/z (N), torque x/y/z (Nm).
    # Populated either directly from the recorded
    # `.../external_wrench_in_base_frame` topic (new episodes), or -- when that topic is absent
    # (existing episodes) -- DERIVED by rotating each recorded K-frame sample with the
    # nearest-in-time `current_pose` orientation, ASSUMING EE_T_K = identity (see
    # `mcap_episode_reader.read_episode`). Empty if neither source is available.
    gripper: TimedSeries | None  # gripper joint_states
    cameras: dict[str, VideoPacketStream]  # key: "wrist"/"exterior_1"/"exterior_2"
