from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from franka_vr.webxr_frames import SAFE_BUTTONS  # noqa: E402
from franka_vr.webxr_pose_source import (  # noqa: E402
    DEFAULT_MAX_POSE_AGE_S,
    WebXRPoseSource,
    select_pose_source,
)


class FakeClock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


def _identity_column_major():
    return [
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]


def _payload(*, squeeze=True, stick=(0.4, -0.6)):
    hand = {
        "matrix": _identity_column_major(),
        "squeeze": squeeze, "squeezeValue": 1.0 if squeeze else 0.0,
        "trigger": 0.3, "triggerPressed": False,
        "stickClick": False, "stick": list(stick),
        "face1": False, "face2": False,
    }
    return {"hands": {"right": dict(hand), "left": dict(hand)}}


def test_default_max_age_is_100ms():
    assert DEFAULT_MAX_POSE_AGE_S == pytest.approx(0.10)


def test_fresh_frame_passes_through():
    clock = FakeClock()
    source = WebXRPoseSource(clock=clock)
    source.submit(_payload())
    transforms, buttons = source.get_transformations_and_buttons()
    assert set(transforms) == {"l", "r"}
    assert buttons["RG"] is True
    assert buttons["rightJS"] == (0.4, -0.6)


def test_no_frame_yet_is_safe():
    source = WebXRPoseSource(clock=FakeClock())
    transforms, buttons = source.get_transformations_and_buttons()
    assert transforms == {}
    assert buttons == SAFE_BUTTONS


def test_stale_frame_yields_no_transforms_and_safe_buttons():
    clock = FakeClock()
    source = WebXRPoseSource(clock=clock)
    source.submit(_payload())
    clock.advance(0.11)
    transforms, buttons = source.get_transformations_and_buttons()
    assert transforms == {}
    assert buttons == SAFE_BUTTONS


def test_frame_just_inside_the_window_is_still_used():
    clock = FakeClock()
    source = WebXRPoseSource(clock=clock)
    source.submit(_payload())
    clock.advance(0.09)
    transforms, _ = source.get_transformations_and_buttons()
    assert set(transforms) == {"l", "r"}


def test_disconnect_is_treated_as_stale():
    clock = FakeClock()
    source = WebXRPoseSource(clock=clock)
    source.submit(_payload())
    source.mark_disconnected()
    transforms, buttons = source.get_transformations_and_buttons()
    assert transforms == {}
    assert buttons == SAFE_BUTTONS


def test_dry_run_opens_the_clutch_and_zeroes_the_sticks():
    """Base and lift obey the sticks without the clutch, so dry-run must zero both."""
    clock = FakeClock()
    source = WebXRPoseSource(clock=clock, dry_run=True)
    source.submit(_payload(squeeze=True, stick=(0.9, 0.9)))
    transforms, buttons = source.get_transformations_and_buttons()
    assert set(transforms) == {"l", "r"}  # poses still flow so mapping is observable
    assert buttons["RG"] is False
    assert buttons["LG"] is False
    assert buttons["rightJS"] == (0.0, 0.0)
    assert buttons["leftJS"] == (0.0, 0.0)


def test_source_satisfies_the_reader_contract():
    source = WebXRPoseSource(clock=FakeClock())
    transforms, buttons = source.get_transformations_and_buttons()
    assert isinstance(transforms, dict)
    assert isinstance(buttons, dict)
    source.submit(_payload())
    transforms, _ = source.get_transformations_and_buttons()
    assert isinstance(transforms["r"], np.ndarray)
    assert transforms["r"].shape == (4, 4)


def test_malformed_payload_does_not_replace_a_good_frame():
    clock = FakeClock()
    source = WebXRPoseSource(clock=clock)
    source.submit(_payload())
    source.submit({"hands": {"right": {"matrix": [1.0]}}})
    transforms, _ = source.get_transformations_and_buttons()
    assert transforms == {}


def test_select_pose_source_defaults_to_apk():
    assert select_pose_source({}, lambda: "apk", lambda: "webxr") == "apk"
    assert select_pose_source({"VR_POSE_SOURCE": "apk"}, lambda: "apk", lambda: "webxr") == "apk"


def test_select_pose_source_honours_webxr():
    assert select_pose_source({"VR_POSE_SOURCE": "webxr"}, lambda: "apk", lambda: "webxr") == "webxr"
    assert select_pose_source({"VR_POSE_SOURCE": "WebXR"}, lambda: "apk", lambda: "webxr") == "webxr"
