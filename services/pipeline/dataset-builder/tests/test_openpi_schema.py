"""Validate the fr3_station modality.json against the DROID/openpi layout.

Hardware-free. Run with:
  MODALITY_JSON=deployments/fr3_station/modality.json \
    python -m pytest services/pipeline/dataset-builder/tests/test_openpi_schema.py -v
"""
import json
import os

import pytest


@pytest.fixture
def modality():
    path = os.environ.get(
        "MODALITY_JSON",
        os.path.join(os.path.dirname(__file__), "../../../../deployments/fr3_station/modality.json"),
    )
    with open(path) as f:
        return json.load(f)


def _span(slc):
    return slc["start"], slc["end"]


def test_state_droid_cartesian_front_then_extras(modality):
    st = modality["state"]
    assert _span(st["cartesian_position"]) == (0, 6)   # measured EE pose, DROID euler-xyz
    assert _span(st["gripper_position"]) == (6, 7)     # DROID 0=open..1=closed
    assert _span(st["joint_position"]) == (7, 14)      # extras after the DROID subset
    assert _span(st["external_wrench"]) == (14, 20)
    assert "joint_velocity" not in st


def test_action_is_absolute_cartesian_pose_plus_gripper_7dim(modality):
    act = modality["action"]
    assert _span(act["cartesian_position"]) == (0, 6)  # absolute commanded pose, pre-IK
    assert _span(act["gripper_position"]) == (6, 7)
    assert "joint_velocity" not in act


def test_three_droid_camera_views(modality):
    vid = modality["video"]
    assert set(vid) == {"exterior_image_1_left", "exterior_image_2_left", "wrist_image_left"}
    for v in vid.values():
        assert v["original_key"].startswith("observation.images.")


def test_state_slices_are_contiguous_and_nonoverlapping(modality):
    spans = sorted(_span(v) for v in modality["state"].values())
    assert spans[0][0] == 0
    for (a_start, a_end), (b_start, b_end) in zip(spans, spans[1:]):
        assert a_end == b_start  # contiguous, no gaps/overlap


def test_action_slices_are_contiguous_and_nonoverlapping(modality):
    spans = sorted(_span(v) for v in modality["action"].values())
    assert spans[0][0] == 0
    for (a_start, a_end), (b_start, b_end) in zip(spans, spans[1:]):
        assert a_end == b_start  # contiguous, no gaps/overlap
