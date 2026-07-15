"""Tests for franka_policy.config — the action_space / state_dim extension.

PURE Python (yaml optional). Confirms the derived state width (7 euler / 10
rot6d), the default stays euler (back-compat), from_yaml round-trips the new key,
and an unknown action_space is rejected.
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from franka_policy.config import PolicyConfig


def test_default_action_space_is_euler_dim_7():
    cfg = PolicyConfig()
    assert cfg.action_space == "euler"
    assert cfg.state_dim == 7


def test_rot6d_action_space_dim_10():
    cfg = PolicyConfig(action_space="rot6d")
    assert cfg.state_dim == 10


def test_invalid_action_space_rejected():
    with pytest.raises(ValueError):
        PolicyConfig(action_space="quaternion")


def test_from_yaml_loads_action_space(tmp_path):
    pytest.importorskip("yaml")
    p = tmp_path / "cfg.yml"
    p.write_text("namespace: fr3\naction_space: rot6d\n")
    cfg = PolicyConfig.from_yaml(str(p))
    assert cfg.action_space == "rot6d"
    assert cfg.state_dim == 10


# ------------------------------------------------------------- A1 cadence default
def test_default_cadence_is_per_step():
    # A1: the DROID-faithful temporal-ensembling cadence is now the default.
    assert PolicyConfig().cadence == "per_step"


def test_per_step_maps_to_refill_threshold_one():
    # The node derives the buffer refill threshold from cadence: per_step -> 1.0
    # (re-infer every tick), anything else -> refill_threshold. Mirror that
    # mapping here so the per_step refill semantics are pinned without rclpy.
    def threshold(cfg):
        return 1.0 if cfg.cadence == "per_step" else cfg.refill_threshold
    assert threshold(PolicyConfig()) == 1.0
    assert threshold(PolicyConfig(cadence="chunked_async", refill_threshold=0.5)) == 0.5


# ------------------------------------------------------------- A2 gripper_max_delta
def test_default_gripper_max_delta_is_quarter():
    assert PolicyConfig().gripper_max_delta == 0.25


# ------------------------------------------------------------- A4 output_mode
def test_default_output_mode_is_joint_target():
    assert PolicyConfig().output_mode == "joint_target"


def test_output_mode_cartesian_pose_accepted():
    assert PolicyConfig(output_mode="cartesian_pose").output_mode == "cartesian_pose"


def test_invalid_output_mode_rejected():
    with pytest.raises(ValueError):
        PolicyConfig(output_mode="velocity")


def test_from_yaml_loads_new_keys(tmp_path):
    pytest.importorskip("yaml")
    p = tmp_path / "cfg.yml"
    p.write_text(
        "cadence: per_step\ngripper_max_delta: 0.1\noutput_mode: cartesian_pose\n")
    cfg = PolicyConfig.from_yaml(str(p))
    assert cfg.cadence == "per_step"
    assert cfg.gripper_max_delta == 0.1
    assert cfg.output_mode == "cartesian_pose"


# ------------------------------------------------------------- ee_z_offset
def test_default_ee_z_offset_is_zero():
    assert PolicyConfig().ee_z_offset == 0.0


def test_ee_z_offset_accepted_nonzero():
    assert PolicyConfig(ee_z_offset=0.01).ee_z_offset == 0.01


def test_from_yaml_loads_ee_z_offset(tmp_path):
    pytest.importorskip("yaml")
    p = tmp_path / "cfg.yml"
    p.write_text("ee_z_offset: 0.01\n")
    cfg = PolicyConfig.from_yaml(str(p))
    assert cfg.ee_z_offset == 0.01


# ------------------------------------------------------- max_image_age_s
def test_default_max_image_age_s_is_half_second():
    assert PolicyConfig().max_image_age_s == 0.5


def test_max_image_age_s_accepted_disabled():
    # <= 0 disables the image-staleness gate (see obs_builder.stale_roles).
    assert PolicyConfig(max_image_age_s=0.0).max_image_age_s == 0.0
    assert PolicyConfig(max_image_age_s=-1.0).max_image_age_s == -1.0


def test_from_yaml_loads_max_image_age_s(tmp_path):
    pytest.importorskip("yaml")
    p = tmp_path / "cfg.yml"
    p.write_text("max_image_age_s: 1.5\n")
    cfg = PolicyConfig.from_yaml(str(p))
    assert cfg.max_image_age_s == 1.5
