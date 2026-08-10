from __future__ import annotations

from enum import Enum
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, ValidationInfo, field_validator, model_validator
from pydantic_yaml import parse_yaml_file_as

#: ``leader_device`` value identifying the VR (Quest) teleop leader published by the
#: franka-vr node. Used to key VR-specific behaviour (e.g. the VR headset health chip).
FRANKA_VR_LEADER_DEVICE: str = "franka_vr"


class Metadata(BaseModel):
    """Metadata for the station configuration."""

    station_id: str


class ROSMessageType(Enum):
    """Enumeration of supported message types."""

    TWIST_STAMPED = "geometry_msgs/Twist Message"
    JOINT_STATE = "sensor_msgs/JointState"
    FLOAT32 = "std_msgs/Float32"
    POSE_STAMPED = "geometry_msgs/PoseStamped"


class Identity(BaseModel):
    """Transformation for the identity input."""

    type: Literal["identity"]


class Noop(BaseModel):
    """Transformation for the noop input."""

    type: Literal["noop"]


class TeleopRobotConfig(BaseModel):
    """Configuration for a teleoperation robot (config field)."""

    model_config = ConfigDict(
        use_enum_values=True,  # Use enum values for serialization
        from_attributes=True,
    )

    namespace: str
    ros_message_type: ROSMessageType
    leader_topic: str
    leader_device: str
    #: Authoritative liveness topic; when omitted, monitoring falls back to ``leader_topic``.
    monitor_topic: str | None = None
    transformations: list[Noop | Identity] | None = None
    follower_topic: str
    follower_device: str
    #: Whether TeleopService should create a leader→follower bridge for this entry.
    #: Keep metadata entries with this disabled when another component (for example
    #: control-source-mux) is the authoritative follower-topic publisher.
    bridge_enabled: bool = True
    observer_topics: list[str] | None = None

    def resolve_topic(self, topic: str) -> str:
        """Resolve a topic to an absolute ROS2 topic path.

        Topics in config are namespace-relative (e.g. "leader/gello/joint_states").
        This prepends "/{namespace}/" to produce the full path. If the topic is
        already absolute (starts with "/"), it is returned as-is.
        """
        if not topic:
            return topic
        if topic.startswith("/"):
            return topic
        ns = self.namespace.strip("/")
        return f"/{ns}/{topic}" if ns else f"/{topic}"


class TeleopRobot(BaseModel):
    """Configuration for a teleoperation robot in the station (with config key)."""

    id: str
    type: str
    config: TeleopRobotConfig

    @field_validator("config", mode="before")
    @classmethod
    def validate_config(cls, v: dict[str, Any], info: ValidationInfo) -> TeleopRobotConfig:
        """Validate and parse the config field for TeleopRobot."""
        return TeleopRobotConfig.model_validate(v)


class RealSenseCameraRGBConfig(BaseModel):
    """Configuration for the RGB stream of a RealSense camera."""

    topic: str


class RealSenseCameraDepthConfig(BaseModel):
    """Configuration for the Depth stream of a RealSense camera."""

    topic: str


class RealSenseCameraConfig(BaseModel):
    """Configuration for a RealSense camera observer device (with optional rgb and depth)."""

    model_config = ConfigDict(from_attributes=True)

    rgb: RealSenseCameraRGBConfig | None = None
    depth: RealSenseCameraDepthConfig | None = None


class ZedCameraRGBConfig(BaseModel):
    """Configuration for the RGB stream of a ZED camera."""

    topic: str


class ZedCameraConfig(BaseModel):
    """Configuration for a ZED camera observer device.

    Configure either ``rgb`` for a single rectified stream,
    or ``rgb_left`` and ``rgb_right`` for both stereo streams.
    """

    model_config = ConfigDict(from_attributes=True)

    rgb: ZedCameraRGBConfig | None = None
    rgb_left: ZedCameraRGBConfig | None = None
    rgb_right: ZedCameraRGBConfig | None = None

    @model_validator(mode="after")
    def check_stream_config(self) -> ZedCameraConfig:
        """Validate that either rgb or both rgb_left/rgb_right are set, not both."""
        has_mono = self.rgb is not None
        has_stereo = self.rgb_left is not None or self.rgb_right is not None
        if has_mono and has_stereo:
            raise ValueError("Set either 'rgb' or both 'rgb_left'/'rgb_right', not both.")
        if has_stereo and (self.rgb_left is None or self.rgb_right is None):
            raise ValueError("Both 'rgb_left' and 'rgb_right' must be set for stereo.")
        return self


class RobotObserverConfig(BaseModel):
    """Configuration for a robot observer device."""

    model_config = ConfigDict(from_attributes=True)

    topics: list[str]


class ObserverDevice(BaseModel):
    """Configuration for an observer device."""

    id: str
    type: str
    config: RealSenseCameraConfig | ZedCameraConfig | RobotObserverConfig

    @field_validator("config", mode="before")
    @classmethod
    def validate_config(
        cls, v: dict[str, str], info: ValidationInfo
    ) -> RealSenseCameraConfig | ZedCameraConfig | RobotObserverConfig:
        """Validate and parse the config field based on the type field."""
        t: str | None = info.data.get("type")
        if t == "REALSENSE_CAMERA":
            return RealSenseCameraConfig.model_validate(v)
        if t == "ZED_CAMERA":
            return ZedCameraConfig.model_validate(v)
        if t == "ROBOT_OBSERVER":
            return RobotObserverConfig.model_validate(v)
        raise ValueError(f"Unknown observer device type: {t}")


class PlatformConfig(BaseModel):
    """Non-arm platform units declared for this deployment.

    Arms are never declared here — they are derived from ``teleop_robots``. The
    name templates below are *layout* facts that apply to every declared arm, not arm
    declarations: they say how this rig's controller_manager, state broadcasters and
    ros2_control hardware components are named, with ``{arm}`` standing in for each
    arm's namespace.

    Absent block == no spine, no base, inference available, franka_ros2 stock
    controller layout (fr3_droid).
    """

    spine: bool = False
    base: bool = False
    #: Whether this deployment has a policy/inference stack at all.
    inference: bool = True
    #: ``controller_manager`` node namespace, ``{arm}`` = the arm's namespace. The stock
    #: franka_ros2 layout gives every arm its own CM (``/fr3/controller_manager``);
    #: fr3_mobile_duo runs ONE root ``/controller_manager`` over a combined URDF.
    controller_manager_namespace: str = "/{arm}/controller_manager"
    #: ``franka_robot_state_broadcaster`` controller name, ``{arm}`` = the arm's
    #: namespace. A single controller_manager requires globally unique controller names,
    #: so fr3_mobile_duo sets ``{arm}_franka_robot_state_broadcaster``.
    robot_state_broadcaster: str = "franka_robot_state_broadcaster"
    #: ``ros2_control`` hardware component name for each arm, ``{arm}`` = the arm's
    #: namespace (fr3_mobile_duo: ``{arm}_FrankaHardwareInterface``, matching
    #: franka_description's ``<ros2_control name="${arm_prefix}FrankaHardwareInterface">``).
    #: Unset means "this deployment does not declare one", and the fault-reset flow's
    #: hardware-component re-activation step is skipped entirely — a wrong component
    #: name would turn every fault-reset into a hard failure, so this is opt-in per rig
    #: rather than guessed from the namespace.
    hardware_component: str | None = None


class Embodiment(BaseModel):
    """Configuration for the embodiment."""

    #: Whether to derive a synthetic VR headset device from ``franka_vr`` teleop metadata.
    register_vr_headset: bool = True
    teleop_robots: list[TeleopRobot] | None = None
    observer_devices: list[ObserverDevice] | None = None
    platform: PlatformConfig | None = None

    def _validate_teleop_robot_ids(self) -> None:
        """Validate that teleop robot IDs are unique and contain no '-' or whitespace."""
        ids: list[str] = [robot.id for robot in self.teleop_robots or []]
        if len(ids) != len(set(ids)):
            raise ValueError("All teleop_robots must have unique IDs.")
        for id_ in ids:
            if "-" in id_ or " " in id_:
                raise ValueError(f"Invalid ID '{id_}': IDs must not contain '-' or whitespace.")

    def _validate_teleop_robot_namespace_pairs(self) -> None:
        """Validate that (namespace, follower_device) pairs are unique across teleop robots."""
        namespace_actuator_pairs: dict[tuple[str, str], str] = {}
        for robot in self.teleop_robots or []:
            pair = (robot.config.namespace, robot.config.follower_device)
            if pair in namespace_actuator_pairs:
                raise ValueError(
                    f"All teleop_robots must have unique (namespace, follower_device) pairs. "
                    f"Robots with IDs '{namespace_actuator_pairs[pair]}' and '{robot.id}' "
                    f"share the same namespace '{pair[0]}' and follower_device '{pair[1]}'."
                )
            namespace_actuator_pairs[pair] = robot.id

    def model_post_init(self, __context: dict[str, Any] | None = None) -> None:
        """Post-initialization validation."""
        if self.teleop_robots:
            self._validate_teleop_robot_ids()
            self._validate_teleop_robot_namespace_pairs()

        if self.observer_devices:
            ids = [d.id for d in self.observer_devices]
            if len(ids) != len(set(ids)):
                raise ValueError("All observer_devices must have unique IDs.")
            for id_ in ids:
                if "-" in id_ or " " in id_:
                    raise ValueError(f"Invalid ID '{id_}': IDs must not contain '-' or whitespace.")


class StationConfig(BaseModel):
    """Configuration for the station."""

    STATION_CONFIG_PATH: str = "config_station.yml"
    metadata: Metadata
    embodiment: Embodiment

    @classmethod
    def from_yaml(cls, file_path: str = STATION_CONFIG_PATH) -> StationConfig:
        """Load station configuration from a YAML file.

        Args:
            file_path: Path to the YAML configuration file. Defaults to STATION_CONFIG_PATH.

        Returns:
            A StationConfig instance loaded from the YAML file.
        """
        return parse_yaml_file_as(cls, file_path)


def load_station_config() -> StationConfig:
    """Load station configuration from a YAML file.

    Returns:
        A StationConfig instance loaded from the YAML file.
    """
    return StationConfig.from_yaml()
