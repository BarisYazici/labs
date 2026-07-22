"""Tests for the contract-selected policy configuration."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from franka_policy.config import MODEL_CONTRACTS, PolicyConfig


def test_default_is_the_droid_contract():
    cfg = PolicyConfig()
    assert cfg.profile == "droid_ft5"
    assert cfg.contract is MODEL_CONTRACTS["droid_ft5"]
    assert (cfg.state_dim, cfg.action_dim) == (10, 10)
    assert cfg.gripper_invert is True
    assert cfg.endpoint == ""
    assert cfg.max_state_age_s == 0.5
    assert cfg.max_gripper_age_s == 0.5


def test_station_contract_resolves_without_per_axis_options():
    cfg = PolicyConfig(profile="fr3_station_rot6d10")
    assert cfg.contract is MODEL_CONTRACTS["fr3_station_rot6d10"]
    assert (cfg.state_dim, cfg.action_dim) == (10, 10)


def test_from_yaml_rejects_unknown_contract_axis(tmp_path):
    pytest.importorskip("yaml")
    path = tmp_path / "config.yml"
    path.write_text("deprecated_contract_axis: ignored\n")
    with pytest.raises(ValueError, match="deprecated_contract_axis"):
        PolicyConfig.from_yaml(str(path))


def test_from_yaml_accepts_gripper_invert(tmp_path):
    pytest.importorskip("yaml")
    path = tmp_path / "config.yml"
    path.write_text("profile: droid_ft5\ngripper_invert: false\n")
    cfg = PolicyConfig.from_yaml(str(path))
    assert cfg.gripper_invert is False


def test_unknown_profile_rejected():
    with pytest.raises(ValueError, match="profile"):
        PolicyConfig(profile="unknown")


def test_default_cadence_is_per_step():
    assert PolicyConfig().cadence == "per_step"


def test_per_step_maps_to_refill_threshold_one():
    def threshold(cfg):
        return 1.0 if cfg.cadence == "per_step" else cfg.refill_threshold

    assert threshold(PolicyConfig()) == 1.0
    assert threshold(PolicyConfig(cadence="chunked_async", refill_threshold=0.5)) == 0.5


def test_output_mode_validation():
    assert PolicyConfig(output_mode="cartesian_pose").output_mode == "cartesian_pose"
    with pytest.raises(ValueError):
        PolicyConfig(output_mode="velocity")


def test_max_image_age_is_configurable():
    assert PolicyConfig(max_image_age_s=0.0).max_image_age_s == 0.0


@pytest.mark.parametrize("field", ["max_state_age_s", "max_gripper_age_s"])
@pytest.mark.parametrize("value", [0.0, -0.1])
def test_feedback_age_limits_must_be_positive(field, value):
    with pytest.raises(ValueError, match=field):
        PolicyConfig(**{field: value})
