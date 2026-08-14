from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from franka_vr.webxr_frames import SAFE_BUTTONS  # noqa: E402
from franka_vr.webxr_pose_source import (  # noqa: E402
    DEFAULT_MAX_POSE_AGE_S,
    MAX_MAX_POSE_AGE_S,
    MIN_MAX_POSE_AGE_S,
    WebXRPoseSource,
    resolve_max_pose_age_s,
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


def _clear_the_handshake(source):
    """Show the released grips a freshly connected browser owes us before motion."""
    source.submit(_payload(squeeze=False))
    source.get_transformations_and_buttons()


def test_fresh_frame_passes_through():
    clock = FakeClock()
    source = WebXRPoseSource(clock=clock)
    _clear_the_handshake(source)
    source.submit(_payload())
    transforms, buttons = source.get_transformations_and_buttons()
    assert set(transforms) == {"l", "r"}
    assert buttons["RG"] is True
    # The payload's -0.6 is "pushed forward"; the y negation makes it +0.6 here.
    assert buttons["rightJS"] == (0.4, 0.6)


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


def test_a_first_frame_with_the_grip_held_cannot_engage_teleop():
    """VRPolicy must ACCEPT the frame (so it holds) but see an open clutch.

    A frame with no transforms would hit `if poses == {}: continue`, which discards
    our safe buttons too -- so the complete frame is the point.
    """
    clock = FakeClock()
    source = WebXRPoseSource(clock=clock)
    source.submit(_payload(squeeze=True, stick=(0.9, 0.9)))
    transforms, buttons = source.get_transformations_and_buttons()
    assert set(transforms) == {"l", "r"}
    assert buttons["RG"] is False
    assert buttons["LG"] is False
    assert buttons["rightJS"] == (0.0, 0.0)
    assert buttons["leftJS"] == (0.0, 0.0)


def test_a_release_arms_the_clutch_for_the_next_squeeze():
    clock = FakeClock()
    source = WebXRPoseSource(clock=clock)
    source.submit(_payload(squeeze=False))
    source.get_transformations_and_buttons()
    source.submit(_payload(squeeze=True))
    _, buttons = source.get_transformations_and_buttons()
    assert buttons["RG"] is True
    assert buttons["LG"] is True


def test_a_staleness_gap_forces_a_clean_re_engage():
    """The squeeze held across the gap must not resume motion from a stale origin."""
    clock = FakeClock()
    source = WebXRPoseSource(clock=clock)
    _clear_the_handshake(source)
    source.submit(_payload(squeeze=True))
    assert source.get_transformations_and_buttons()[1]["RG"] is True

    clock.advance(0.11)
    assert source.get_transformations_and_buttons()[0] == {}

    # Frames are back, but the grip was never released, so the clutch stays open.
    source.submit(_payload(squeeze=True))
    transforms, buttons = source.get_transformations_and_buttons()
    assert set(transforms) == {"l", "r"}
    assert buttons["RG"] is False

    source.submit(_payload(squeeze=False))
    source.get_transformations_and_buttons()
    source.submit(_payload(squeeze=True))
    assert source.get_transformations_and_buttons()[1]["RG"] is True


def test_mark_disconnected_re_arms_the_handshake():
    clock = FakeClock()
    source = WebXRPoseSource(clock=clock)
    _clear_the_handshake(source)
    source.mark_disconnected()
    source.submit(_payload(squeeze=True))
    _, buttons = source.get_transformations_and_buttons()
    assert buttons["RG"] is False


def test_source_satisfies_the_reader_contract():
    source = WebXRPoseSource(clock=FakeClock())
    transforms, buttons = source.get_transformations_and_buttons()
    assert isinstance(transforms, dict)
    assert isinstance(buttons, dict)
    source.submit(_payload())
    transforms, _ = source.get_transformations_and_buttons()
    assert isinstance(transforms["r"], np.ndarray)
    assert transforms["r"].shape == (4, 4)


def test_malformed_payload_invalidates_the_previous_frame():
    clock = FakeClock()
    source = WebXRPoseSource(clock=clock)
    source.submit(_payload())
    source.submit({"hands": {"right": {"matrix": [1.0]}}})
    transforms, _ = source.get_transformations_and_buttons()
    assert transforms == {}


class RecordingLogger:
    """Stands in for a ROS logger: records (level, message) pairs."""

    def __init__(self):
        self.messages = []

    def info(self, message):
        self.messages.append(("info", message))

    def warning(self, message):
        self.messages.append(("warning", message))

    def error(self, message):
        self.messages.append(("error", message))


def test_the_injected_logger_hears_about_a_gap_and_the_recovery():
    """The WebXR path was entirely silent; a dropout must be visible in the ROS log."""
    clock = FakeClock()
    logger = RecordingLogger()
    source = WebXRPoseSource(clock=clock, logger=logger)
    _clear_the_handshake(source)
    source.submit(_payload(squeeze=True))
    source.get_transformations_and_buttons()
    clock.advance(0.11)
    source.get_transformations_and_buttons()
    source.submit(_payload(squeeze=False))
    source.get_transformations_and_buttons()

    levels = [level for level, _ in logger.messages]
    assert "warning" in levels, "a staleness gap must be logged"
    assert any("release both grips" in message for _, message in logger.messages)
    assert levels.count("info") >= 2, "the initial and post-gap re-engage must both be logged"


def test_max_pose_age_accepts_the_documented_default_and_the_band_edges():
    assert resolve_max_pose_age_s(None) == pytest.approx(DEFAULT_MAX_POSE_AGE_S)
    assert resolve_max_pose_age_s("") == pytest.approx(DEFAULT_MAX_POSE_AGE_S)
    assert resolve_max_pose_age_s("0.10") == pytest.approx(0.10)
    assert resolve_max_pose_age_s(MIN_MAX_POSE_AGE_S) == pytest.approx(MIN_MAX_POSE_AGE_S)
    assert resolve_max_pose_age_s(MAX_MAX_POSE_AGE_S) == pytest.approx(MAX_MAX_POSE_AGE_S)


@pytest.mark.parametrize("raw", ["10", "-1", "1e9", "0", "0.001", "not-a-number"])
def test_max_pose_age_outside_the_band_is_refused_by_name(raw):
    """This cutoff is the only new safety mechanism here; a typo must not disable it."""
    with pytest.raises(ValueError, match="VR_POSE_MAX_AGE_S"):
        resolve_max_pose_age_s(raw)


def test_select_pose_source_defaults_to_apk():
    assert select_pose_source({}, lambda: "apk", lambda: "webxr") == "apk"
    assert select_pose_source({"VR_POSE_SOURCE": "apk"}, lambda: "apk", lambda: "webxr") == "apk"


def test_select_pose_source_honours_webxr():
    assert select_pose_source({"VR_POSE_SOURCE": "webxr"}, lambda: "apk", lambda: "webxr") == "webxr"
    assert select_pose_source({"VR_POSE_SOURCE": "WebXR"}, lambda: "apk", lambda: "webxr") == "webxr"


class SeverityLockedLogger:
    """Reproduces rclpy's constraint: a call site may not change severity.

    rclpy caches severity per caller source location, so routing info and warning
    through one shared line raises on the second severity. The real failure was worse
    than a lost log line: it escaped into VRPolicy's reader thread and stopped all pose
    reading, so the arm held its last target with no fault reported anywhere.
    """

    def __init__(self):
        self.seen = []
        self._locked = None

    def _check(self, severity, message):
        if self._locked is not None and self._locked != severity:
            raise ValueError("Logger severity cannot be changed between calls.")
        self._locked = severity
        self.seen.append((severity, message))

    def info(self, message):
        self._check("info", message)

    def warning(self, message):
        self._check("warning", message)


def test_logging_failure_never_breaks_pose_reading():
    clock = FakeClock()
    logger = SeverityLockedLogger()
    source = WebXRPoseSource(clock=clock, logger=logger)

    # Arm the handshake via a staleness gap, which logs a warning...
    source.submit(_payload(squeeze=True))
    clock.advance(0.2)
    assert source.get_transformations_and_buttons() == ({}, SAFE_BUTTONS)

    # ...then clear it with a release, which logs at a DIFFERENT severity. A shared
    # call site raises here, and that exception used to reach the reader thread.
    source.submit(_payload(squeeze=False))
    transforms, buttons = source.get_transformations_and_buttons()
    assert set(transforms) == {"l", "r"}
    assert buttons["RG"] is False

    # And the clutch handshake still works after the logger misbehaved.
    source.submit(_payload(squeeze=True))
    _, buttons = source.get_transformations_and_buttons()
    assert buttons["RG"] is True


def test_both_severities_are_routed_to_their_own_logger_method():
    clock = FakeClock()

    class Recorder:
        def __init__(self):
            self.calls = []

        def info(self, message):
            self.calls.append(("info", message))

        def warning(self, message):
            self.calls.append(("warning", message))

    logger = Recorder()
    source = WebXRPoseSource(clock=clock, logger=logger)

    # The source starts armed, so reaching the warning needs the realistic sequence:
    # release to clear the handshake (info), engage, then lose the stream (warning).
    source.submit(_payload(squeeze=False))
    source.get_transformations_and_buttons()
    source.submit(_payload(squeeze=True))
    source.get_transformations_and_buttons()
    clock.advance(0.2)
    source.get_transformations_and_buttons()

    severities = [severity for severity, _ in logger.calls]
    assert "info" in severities, "clearing the handshake must inform"
    assert "warning" in severities, "losing the stream while engaged must warn"
