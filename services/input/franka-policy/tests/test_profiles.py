"""Tests for the two explicit policy model contracts."""
import json
import os
import sys

import numpy as np
import pytest

_REPO = os.path.normpath(
    os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "..", "..")
)
_ROBOTIQ = os.path.join(_REPO, "services", "libs", "robotiq_conventions", "src")
if _ROBOTIQ not in sys.path:
    sys.path.insert(0, _ROBOTIQ)
_PKG = os.path.normpath(
    os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "src", "franka_policy")
)
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)

from config import MODEL_CONTRACTS, ModelContract, PolicyConfig  # noqa: E402
from obs_builder import adapt_observation, euler_xyz_to_rot6d  # noqa: E402
from robotiq_conventions import knuckle_rad_to_closed01  # noqa: E402

_FIXTURE = os.path.join(os.path.dirname(os.path.realpath(__file__)),
                        "fixtures", "fr3_station_rot6d10_golden.json")
_DROID_FIXTURE = os.path.join(os.path.dirname(os.path.realpath(__file__)),
                              "fixtures", "droid_ft5_state10_golden.json")


def _golden_frames():
    with open(_FIXTURE) as fh:
        return json.load(fh)["frames"]


def _droid_frame():
    with open(_DROID_FIXTURE) as fh:
        fixture = json.load(fh)
    assert fixture["source"] == "act_wrench_dagger_ft5 observation convention"
    assert "raw Robotiq knuckle radians" in fixture["note"]
    return fixture["frame"]


def test_only_the_two_production_contracts_exist():
    assert set(MODEL_CONTRACTS) == {"droid_ft5", "fr3_station_rot6d10"}


def test_contract_registry_matches_the_two_explicit_semantics():
    droid = MODEL_CONTRACTS["droid_ft5"]
    assert droid.state_segments == ("cartesian_position", "gripper_position")
    assert droid.state_rotation == droid.action_rotation == "rot6d"
    assert droid.observation_pose_frame == droid.action_pose_frame == "fk_policy_site"
    assert droid.state_gripper_axis == droid.action_gripper_axis == "closed01"
    assert droid.ee_z_offset_m == 0.01
    assert (droid.state_dim, droid.action_dim) == (10, 10)

    station = MODEL_CONTRACTS["fr3_station_rot6d10"]
    assert station.state_segments == ("cartesian_position", "gripper_position")
    assert station.state_rotation == station.action_rotation == "rot6d"
    assert station.observation_pose_frame == station.action_pose_frame == "measured_o_t_ee"
    assert station.state_gripper_axis == "knuckle_rad"
    assert station.action_gripper_axis == "closed01"
    assert station.ee_z_offset_m == 0.0
    assert (station.state_dim, station.action_dim) == (10, 10)


@pytest.mark.parametrize(
    "field,value",
    [
        ("state_rotation", "euler"),
        ("action_rotation", "euler"),
        ("observation_pose_frame", "other"),
        ("action_pose_frame", "other"),
        ("state_gripper_axis", "width_percent"),
        ("action_gripper_axis", "knuckle_rad"),
    ],
)
def test_model_contract_rejects_nonliteral_semantics(field, value):
    kwargs = dict(MODEL_CONTRACTS["droid_ft5"].__dict__)
    kwargs[field] = value
    with pytest.raises(ValueError):
        ModelContract(**kwargs)


@pytest.mark.parametrize("frame", _golden_frames(),
                         ids=lambda f: "%s#%d" % (f["episode"], f["frame_index"]))
def test_fr3_station_output_matches_each_stored_state10(frame):
    raw_knuckle = frame["inputs"]["gripper_position"]
    state = adapt_observation(
        MODEL_CONTRACTS["fr3_station_rot6d10"],
        fk_policy_pose6=np.zeros(6),
        measured_o_t_ee_pose6=frame["inputs"]["cartesian_position"],
        gripper_knuckle_rad=raw_knuckle,
    )
    assert state.shape == (10,)
    assert state.dtype == np.float32
    np.testing.assert_array_equal(state, np.asarray(frame["expected_state10"], dtype=np.float32))
    assert state[9] == np.float32(raw_knuckle)


def test_droid_ft5_normalizes_raw_knuckle_and_matches_prior_rot6d_layout():
    frame = _droid_frame()
    raw_knuckle = frame["gripper_knuckle_rad"]
    state = adapt_observation(
        MODEL_CONTRACTS["droid_ft5"],
        fk_policy_pose6=frame["fk_policy_pose6"],
        measured_o_t_ee_pose6=np.zeros(6),
        gripper_knuckle_rad=raw_knuckle,
    )
    pose = np.asarray(frame["fk_policy_pose6"], dtype=np.float64)
    prior_rot6d_builder = np.concatenate(
        [pose[:3], euler_xyz_to_rot6d(pose[3:]), [knuckle_rad_to_closed01(raw_knuckle)]]
    ).astype(np.float32)
    np.testing.assert_array_equal(state, prior_rot6d_builder)
    np.testing.assert_array_equal(state, np.asarray(frame["expected_state10"], dtype=np.float32))
    assert state[9] == pytest.approx(knuckle_rad_to_closed01(raw_knuckle))


def test_policy_config_exposes_selected_contract_dimensions():
    cfg = PolicyConfig(profile="fr3_station_rot6d10")
    assert cfg.contract is MODEL_CONTRACTS["fr3_station_rot6d10"]
    assert (cfg.state_dim, cfg.action_dim) == (10, 10)
    assert cfg.gripper_invert is True


def test_policy_config_rejects_unknown_profile():
    with pytest.raises(ValueError, match="profile"):
        PolicyConfig(profile="no_such_model")


def test_from_yaml_accepts_hardware_gripper_invert(tmp_path):
    pytest.importorskip("yaml")
    p = tmp_path / "cfg.yml"
    p.write_text("profile: droid_ft5\ngripper_invert: false\n")
    assert PolicyConfig.from_yaml(str(p)).gripper_invert is False
