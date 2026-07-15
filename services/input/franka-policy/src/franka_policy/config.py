"""Typed config for the franka-policy node (design §8).

A frozen dataclass so a loaded config is immutable for the lifetime of the node
(no accidental mid-run mutation of e.g. the camera map or control rate).  Defaults
are the ``fr3_inference`` values from the design; ``from_yaml`` loads/overrides
them from ``config_policy.yml`` and expands ``${ENV}`` in the endpoint.
"""
from dataclasses import dataclass, field, fields
import os
from typing import Dict, Tuple


def _default_camera_topics():
    return {
        "wrist": "/wrist/zed_node/rgb/image_rect_color",
        "exterior_1": "/exterior_1/zed_node/rgb/image_rect_color",
        "exterior_2": "/exterior_2/zed_node/rgb/image_rect_color",
    }


@dataclass(frozen=True)
class PolicyConfig:
    namespace: str = "fr3"
    control_hz: float = 15.0
    # ws://host:port of the GPU inference server (from ${GPU_INFER_ENDPOINT});
    # "fake" selects the in-process FakeTransport (no GPU, no network).
    endpoint: str = "fake"
    task: str = ""                              # language instruction (may be "")
    # Inference cadence (design §6). Default is the DROID-faithful "per_step":
    # the node maps it to refill_threshold 1.0 so any consumed action triggers a
    # re-infer, reproducing ACT temporal-ensembling (re-infer every 15 Hz tick).
    # LATENCY CAVEAT: per_step re-infers on EVERY tick, so the GPU server must
    # sustain a <1/control_hz round-trip; if it can't keep up the buffer underruns
    # and the tick HOLDs (republishes measured q) until the next chunk lands.
    # "chunked_async" re-infers only below refill_threshold (lower wire/GPU load,
    # but injects a chunk-boundary discontinuity on each refill).
    cadence: str = "per_step"                   # "per_step" (default) | "chunked_async"
    refill_threshold: float = 0.5               # chunked_async only: re-infer below this fraction of horizon
    jpeg_quality: int = 90
    image_size: Tuple[int, int] = (480, 640)    # (H, W) ACT training resolution
    gripper_invert: bool = True                 # this Robotiq rig is inverted (see config_vr.yml)
    # Per-tick gripper-delta clamp (fraction of full travel, policy convention
    # 0=open..1=closed). DROID rate-limits the gripper at max_gripper_delta=0.25/
    # step instead of commanding the absolute target each tick; we match that so
    # the commanded gripper position can move at most ±gripper_max_delta from the
    # measured position per tick (a full open<->close then ramps over 4 ticks).
    # Applied BEFORE gripper_invert, so the invert handling is unchanged.
    gripper_max_delta: float = 0.25
    # Policy state/action layout (design extension): "euler" = the legacy 7-dim
    # [xyz, rpy, grip]; "rot6d" = the 10-dim [xyz, rot6d(6), grip] of the
    # act_wrench_dagger_ft4 checkpoint (wrap-free Zhou-et-al rotation). Selects
    # which obs_builder build path + tick decode the node uses.
    action_space: str = "euler"                 # "euler" (7) | "rot6d" (10)
    # Per-step joint-delta clamp (rad) applied to the policy IK ONLY (not the
    # shared VR mapper). At control_hz this bounds commanded joint speed:
    # 0.13 rad * 15 Hz ~= 1.95 rad/s, under droid's polymetis joint_vel cap
    # (2.075 rad/s, joints 1-4) and well under the FR3 hard limit (~2.62 rad/s).
    # The stock VR value (0.2 -> 3.0 rad/s) trips `joint_velocity_violation`
    # because labs lacks polymetis's limit_rate/safety layer. Tune here.
    max_joint_delta: float = 0.13
    # Node output interface (design Bucket B). "joint_target" (default, unchanged
    # behavior): the node runs the mujoco IK and publishes absolute joint targets
    # to the joint_follower_controller. "cartesian_pose": the node SKIPS the arm
    # IK and publishes the absolute Cartesian EE pose (PoseStamped) on
    # policy/target_pose for the new cartesian_impedance_controller to realize with
    # its own internal 1 kHz interpolation (the DROID-faithful path). Gripper
    # handling is identical in both modes (rated + inverted Float32 width-percent).
    output_mode: str = "joint_target"           # "joint_target" (default) | "cartesian_pose"
    # World-Z scene calibration added to the commanded target position (meters);
    # positive raises the commanded pose. This is a CALIBRATION knob, not a frame
    # correction (the frame-level TCP fix lives in POLICY_EE_SITE /
    # wrist_tcp_site) -- it compensates for the physical table height differing
    # slightly from the training scene. Applied in action_to_pose7 /
    # action_to_pos_quat, so it affects both the joint_target and cartesian_pose
    # output modes identically. Default 0.0 (no-op, back-compat).
    ee_z_offset: float = 0.0
    # Image-staleness gate (design: frozen-frame incident 2026-07-03 -- a ZED
    # camera died and was rebooted ~90 min later while inference kept running;
    # _build_observation only gated on frame COUNT, never frame AGE, so the
    # policy silently received a frozen frame paired with LIVE proprio). Max
    # age (seconds) of the youngest required camera frame before
    # _build_observation returns None (-> HOLD, same as a buffer underrun)
    # instead of feeding a stale frame to the policy. 0.5s = 15 frames missed
    # at the nominal 30fps ZED rate -- generous enough to ride out normal
    # jitter/a dropped BEST_EFFORT sample, tight enough to catch a dead camera
    # fast. <= 0 DISABLES the gate (back-compat / bring-up with a static test
    # image that never re-publishes). See obs_builder.stale_roles.
    max_image_age_s: float = 0.5
    camera_topics: Dict[str, str] = field(default_factory=_default_camera_topics)

    @property
    def state_dim(self):
        """Observation-state width implied by action_space: 7 (euler) or 10 (rot6d)."""
        return 10 if self.action_space == "rot6d" else 7

    @property
    def action_dim(self):
        """Action-chunk width the server returns; state and action share a layout."""
        return self.state_dim

    def __post_init__(self):
        if self.action_space not in ("euler", "rot6d"):
            raise ValueError(
                "action_space must be 'euler' or 'rot6d', got %r" % (self.action_space,)
            )
        if self.output_mode not in ("joint_target", "cartesian_pose"):
            raise ValueError(
                "output_mode must be 'joint_target' or 'cartesian_pose', got %r"
                % (self.output_mode,)
            )
    @classmethod
    def from_yaml(cls, path):
        """Build a PolicyConfig from a YAML file, ignoring unknown keys.

        ``${ENV}`` references in string values (e.g. endpoint) are expanded from
        the environment; ``image_size`` is coerced to a tuple so the frozen
        instance stays hashable/immutable.
        """
        import yaml

        with open(path) as fh:
            data = yaml.safe_load(fh) or {}

        known = {f.name for f in fields(cls)}
        kwargs = {}
        for key, val in data.items():
            if key not in known:
                continue
            if isinstance(val, str):
                val = os.path.expandvars(val)
            kwargs[key] = val
        if "image_size" in kwargs and kwargs["image_size"] is not None:
            kwargs["image_size"] = tuple(kwargs["image_size"])
        return cls(**kwargs)
