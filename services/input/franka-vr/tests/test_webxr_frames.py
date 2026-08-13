from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from franka_vr.webxr_frames import (  # noqa: E402
    SAFE_BUTTONS,
    buttons_from_payload,
    decode_frame,
    matrix_from_webxr,
    sanitized_stick,
)


def _column_major_translation(x, y, z):
    """A column-major identity-rotation transform, as WebXR reports it."""
    return [
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        x,   y,   z,   1.0,
    ]


def _hand(matrix, **overrides):
    hand = {
        "matrix": matrix,
        "squeeze": False, "squeezeValue": 0.0,
        "trigger": 0.0, "triggerPressed": False,
        "stickClick": False, "stick": [0.0, 0.0],
        "face1": False, "face2": False,
    }
    hand.update(overrides)
    return hand


def test_matrix_from_webxr_transposes_column_major():
    """WebXR is column-major; a missing transpose puts translation in the bottom row."""
    mat = matrix_from_webxr(_column_major_translation(0.1, 0.2, -0.3))
    assert mat[:3, 3] == pytest.approx([0.1, 0.2, -0.3])
    assert mat[3, :] == pytest.approx([0.0, 0.0, 0.0, 1.0])


def test_matrix_from_webxr_keeps_rotation_orientation():
    """A 90 deg rotation about +y must land in the upper-left 3x3, not its transpose."""
    values = [
        0.0, 0.0, -1.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        1.0, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]
    mat = matrix_from_webxr(values)
    assert mat[0, 2] == pytest.approx(1.0)
    assert mat[2, 0] == pytest.approx(-1.0)


def test_matrix_from_webxr_rejects_wrong_length():
    with pytest.raises(ValueError):
        matrix_from_webxr([1.0, 2.0, 3.0])


def test_sanitized_stick_handles_garbage():
    assert sanitized_stick([0.5, -0.25]) == (0.5, -0.25)
    assert sanitized_stick(None) == (0.0, 0.0)
    assert sanitized_stick([0.5]) == (0.0, 0.0)
    assert sanitized_stick([float("nan"), 0.0]) == (0.0, 0.0)


def test_buttons_use_oculus_reader_keys_and_types():
    buttons = buttons_from_payload({
        "right": _hand(_column_major_translation(0, 0, 0), squeeze=True, squeezeValue=1.0,
                       trigger=0.42, triggerPressed=True, stickClick=True,
                       stick=[0.1, -0.2], face1=True, face2=False),
        "left": _hand(_column_major_translation(0, 0, 0), squeeze=False, trigger=0.0,
                      stick=[0.0, 0.6], face1=False, face2=True),
    })
    assert buttons["RG"] is True
    assert buttons["LG"] is False
    assert buttons["rightTrig"] == (0.42,)
    assert buttons["RTr"] is True
    assert buttons["rightGrip"] == (1.0,)
    assert buttons["RJ"] is True
    # y is negated on the way in (see the Gamepad API note in buttons_from_payload).
    assert buttons["rightJS"] == (0.1, 0.2)
    assert buttons["leftJS"] == (0.0, -0.6)
    assert buttons["A"] is True
    assert buttons["B"] is False
    assert buttons["Y"] is True
    assert buttons["X"] is False


def test_stick_y_is_negated_into_the_base_and_lift_convention():
    """WebXR pushes UP as -1; base_twist.py's "+y is FORWARD" and the lift's +y-is-up
    both need the opposite, so forward stick must arrive as +1 or the base drives
    backward and the lift descends."""
    buttons = buttons_from_payload({
        "right": _hand(_column_major_translation(0, 0, 0), stick=[0.0, -1.0]),
        "left": _hand(_column_major_translation(0, 0, 0), stick=[-0.5, 1.0]),
    })
    assert buttons["rightJS"] == (0.0, 1.0)
    # x passes straight through: only the vertical axis disagrees with our contract.
    assert buttons["leftJS"] == (-0.5, -1.0)


def test_a_centred_stick_stays_neutral():
    buttons = buttons_from_payload({
        "right": _hand(_column_major_translation(0, 0, 0), stick=[0.0, 0.0]),
        "left": _hand(_column_major_translation(0, 0, 0), stick=[0.0, 0.0]),
    })
    assert buttons["rightJS"] == SAFE_BUTTONS["rightJS"]
    assert buttons["leftJS"] == SAFE_BUTTONS["leftJS"]


def test_decode_frame_returns_both_hands():
    transforms, buttons = decode_frame({
        "hands": {
            "right": _hand(_column_major_translation(0.1, 0.0, 0.0), squeeze=True),
            "left": _hand(_column_major_translation(-0.1, 0.0, 0.0)),
        }
    })
    assert set(transforms) == {"l", "r"}
    assert transforms["r"][:3, 3] == pytest.approx([0.1, 0.0, 0.0])
    assert buttons["RG"] is True


def test_decode_frame_drops_partial_tracking():
    """One hand missing must yield no transforms at all, and safe buttons."""
    transforms, buttons = decode_frame({
        "hands": {"right": _hand(_column_major_translation(0.1, 0.0, 0.0), squeeze=True)}
    })
    assert transforms == {}
    assert buttons == SAFE_BUTTONS


def test_decode_frame_drops_malformed_matrix():
    transforms, buttons = decode_frame({
        "hands": {
            "right": _hand([1.0, 2.0]),
            "left": _hand(_column_major_translation(0.0, 0.0, 0.0)),
        }
    })
    assert transforms == {}
    assert buttons == SAFE_BUTTONS
