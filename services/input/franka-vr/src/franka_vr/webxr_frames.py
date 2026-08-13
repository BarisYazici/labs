"""Decode WebXR pose frames into the shapes DROID's VRPolicy already expects.

The Quest runs one immersive app at a time, so the teleop APK and a stereo video
view cannot coexist. A WebXR page can provide both, and VRPolicy accepts an
injected reader, so the only new code is this translation layer.

Key names and types mirror oculus_reader's buttons_parser exactly: VRPolicy reads
`buttons["RG"]` for the clutch and `buttons["rightTrig"][0]` for the gripper, so a
renamed key or a bare float instead of a 1-tuple breaks teleop silently.
"""

from __future__ import annotations

from typing import Any, Sequence

import numpy as np

_MATRIX_VALUES = 16

SAFE_BUTTONS: dict[str, Any] = {
    "A": False,
    "B": False,
    "RThU": False,
    "RJ": False,
    "RG": False,
    "RTr": False,
    "X": False,
    "Y": False,
    "LThU": False,
    "LJ": False,
    "LG": False,
    "LTr": False,
    "rightJS": (0.0, 0.0),
    "leftJS": (0.0, 0.0),
    "rightTrig": (0.0,),
    "leftTrig": (0.0,),
    "rightGrip": (0.0,),
    "leftGrip": (0.0,),
}

_TRIGGER_PRESSED_AT = 0.5


def matrix_from_webxr(values: Sequence[float]) -> np.ndarray:
    """Convert a WebXR transform to the row-major 4x4 OculusReader produced.

    XRRigidTransform.matrix is column-major (WebGL convention). Reshaping without
    the transpose leaves translation in the bottom row, which looks like a valid
    matrix and moves the arm wrongly.
    """
    if values is None or len(values) != _MATRIX_VALUES:
        got = 0 if values is None else len(values)
        raise ValueError(f"expected {_MATRIX_VALUES} matrix values, got {got}")
    return np.asarray(values, dtype=float).reshape(4, 4).T


def sanitized_stick(value: Any) -> tuple[float, float]:
    """Mirror the node's own stick hygiene: anything unusable becomes neutral."""
    try:
        x, y = float(value[0]), float(value[1])
    except (TypeError, IndexError, ValueError, KeyError):
        return (0.0, 0.0)
    if not (np.isfinite(x) and np.isfinite(y)):
        return (0.0, 0.0)
    return (x, y)


def _scalar(value: Any) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return 0.0
    return number if np.isfinite(number) else 0.0


def buttons_from_payload(hands: dict) -> dict:
    """Build an oculus_reader-shaped buttons dict from the browser payload."""
    buttons = dict(SAFE_BUTTONS)
    right = hands.get("right") or {}
    left = hands.get("left") or {}

    for hand, grip_key, trig_bool, trig_val, grip_val, click, stick, face1, face2 in (
        (right, "RG", "RTr", "rightTrig", "rightGrip", "RJ", "rightJS", "A", "B"),
        (left, "LG", "LTr", "leftTrig", "leftGrip", "LJ", "leftJS", "X", "Y"),
    ):
        trigger = _scalar(hand.get("trigger"))
        buttons[grip_key] = bool(hand.get("squeeze"))
        buttons[trig_val] = (trigger,)
        buttons[trig_bool] = bool(hand.get("triggerPressed", trigger >= _TRIGGER_PRESSED_AT))
        buttons[grip_val] = (_scalar(hand.get("squeezeValue")),)
        buttons[click] = bool(hand.get("stickClick"))
        # The Gamepad API reports axes[3] as -1 when the stick is pushed UP/forward,
        # while base_twist.py's contract is "+y is FORWARD" and the spine lift treats
        # +y as up. Negate the vertical axis exactly ONCE, here -- sanitized_stick is
        # generic hygiene and must not carry a convention.
        stick_x, stick_y = sanitized_stick(hand.get("stick"))
        # `or 0.0` keeps a centred stick reading 0.0 rather than -0.0 in the logs.
        buttons[stick] = (stick_x, -stick_y or 0.0)
        buttons[face1] = bool(hand.get("face1"))
        buttons[face2] = bool(hand.get("face2"))

    return buttons


def decode_frame(payload: dict) -> tuple[dict[str, np.ndarray], dict]:
    """Decode one browser frame.

    Returns no transforms at all unless both hands are present and well formed:
    VRPolicy skips frames missing either hand, so a partial frame would hold both
    arms anyway, and emitting one hand only invites a half-updated dual-arm state.
    """
    hands = (payload or {}).get("hands") or {}
    right, left = hands.get("right"), hands.get("left")
    if not isinstance(right, dict) or not isinstance(left, dict):
        return {}, dict(SAFE_BUTTONS)
    try:
        transforms = {
            "r": matrix_from_webxr(right.get("matrix")),
            "l": matrix_from_webxr(left.get("matrix")),
        }
    except (ValueError, TypeError):
        return {}, dict(SAFE_BUTTONS)
    return transforms, buttons_from_payload(hands)
