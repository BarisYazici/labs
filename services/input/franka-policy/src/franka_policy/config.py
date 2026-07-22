"""Typed configuration and explicit model contracts for franka-policy."""
from dataclasses import dataclass, field, fields
import os
from typing import Dict, Literal, Tuple


def _default_camera_topics() -> Dict[str, str]:
    return {
        "wrist": "/wrist/zed_node/rgb/image_rect_color",
        "exterior_1": "/exterior_1/zed_node/rgb/image_rect_color",
        "exterior_2": "/exterior_2/zed_node/rgb/image_rect_color",
    }


@dataclass(frozen=True)
class ModelContract:
    """The non-negotiable observation/action semantics of one checkpoint."""

    name: str
    state_segments: tuple[str, ...]
    state_rotation: Literal["rot6d"]
    action_rotation: Literal["rot6d"]
    observation_pose_frame: Literal["fk_policy_site", "measured_o_t_ee"]
    action_pose_frame: Literal["fk_policy_site", "measured_o_t_ee"]
    state_gripper_axis: Literal["closed01", "knuckle_rad"]
    action_gripper_axis: Literal["closed01"]
    ee_z_offset_m: float
    state_dim: int
    action_dim: int

    def __post_init__(self) -> None:
        if self.state_rotation != "rot6d":
            raise ValueError("state_rotation must be 'rot6d'")
        if self.action_rotation != "rot6d":
            raise ValueError("action_rotation must be 'rot6d'")
        valid_frames = {"fk_policy_site", "measured_o_t_ee"}
        if self.observation_pose_frame not in valid_frames:
            raise ValueError("invalid observation_pose_frame")
        if self.action_pose_frame not in valid_frames:
            raise ValueError("invalid action_pose_frame")
        if self.state_gripper_axis not in {"closed01", "knuckle_rad"}:
            raise ValueError("invalid state_gripper_axis")
        if self.action_gripper_axis != "closed01":
            raise ValueError("action_gripper_axis must be 'closed01'")
        if self.state_segments != ("cartesian_position", "gripper_position"):
            raise ValueError("state_segments must be cartesian_position then gripper_position")
        if self.state_dim != 10 or self.action_dim != 10:
            raise ValueError("state_dim and action_dim must both be 10")


MODEL_CONTRACTS = {
    "droid_ft5": ModelContract(
        name="droid_ft5",
        state_segments=("cartesian_position", "gripper_position"),
        state_rotation="rot6d",
        action_rotation="rot6d",
        observation_pose_frame="fk_policy_site",
        action_pose_frame="fk_policy_site",
        state_gripper_axis="closed01",
        action_gripper_axis="closed01",
        ee_z_offset_m=0.01,
        state_dim=10,
        action_dim=10,
    ),
    "fr3_station_rot6d10": ModelContract(
        name="fr3_station_rot6d10",
        state_segments=("cartesian_position", "gripper_position"),
        state_rotation="rot6d",
        action_rotation="rot6d",
        observation_pose_frame="measured_o_t_ee",
        action_pose_frame="measured_o_t_ee",
        state_gripper_axis="knuckle_rad",
        action_gripper_axis="closed01",
        ee_z_offset_m=0.0,
        state_dim=10,
        action_dim=10,
    ),
}

@dataclass(frozen=True)
class PolicyConfig:
    namespace: str = "fr3"
    control_hz: float = 15.0
    endpoint: str = ""
    task: str = ""
    cadence: str = "per_step"
    refill_threshold: float = 0.5
    jpeg_quality: int = 90
    image_size: Tuple[int, int] = (480, 640)
    gripper_invert: bool = True
    gripper_max_delta: float = 0.25
    max_joint_delta: float = 0.13
    output_mode: str = "joint_target"
    max_image_age_s: float = 0.5
    max_state_age_s: float = 0.5
    max_gripper_age_s: float = 0.5
    profile: str = "droid_ft5"
    camera_topics: Dict[str, str] = field(default_factory=_default_camera_topics)

    @property
    def contract(self) -> ModelContract:
        return MODEL_CONTRACTS[self.profile]

    @property
    def state_dim(self) -> int:
        return self.contract.state_dim

    @property
    def action_dim(self) -> int:
        return self.contract.action_dim

    def __post_init__(self) -> None:
        if self.profile not in MODEL_CONTRACTS:
            raise ValueError(
                "unknown profile %r (known: %s)" % (self.profile, sorted(MODEL_CONTRACTS))
            )
        if self.output_mode not in ("joint_target", "cartesian_pose"):
            raise ValueError(
                "output_mode must be 'joint_target' or 'cartesian_pose', got %r"
                % (self.output_mode,)
            )
        for name in ("max_state_age_s", "max_gripper_age_s"):
            if float(getattr(self, name)) <= 0.0:
                raise ValueError(f"{name} must be positive")

    @classmethod
    def from_yaml(cls, path: str) -> "PolicyConfig":
        """Load declared YAML fields and reject unknown configuration."""
        import yaml

        with open(path) as fh:
            data = yaml.safe_load(fh) or {}
        known = {f.name for f in fields(cls)}
        kwargs = {}
        for key, val in data.items():
            if key not in known:
                raise ValueError(
                    f"unknown policy configuration field {key!r}; "
                    "select a complete model profile"
                )
            if isinstance(val, str):
                val = os.path.expandvars(val)
            kwargs[key] = val
        if "image_size" in kwargs and kwargs["image_size"] is not None:
            kwargs["image_size"] = tuple(kwargs["image_size"])
        return cls(**kwargs)
