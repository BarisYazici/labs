from pathlib import Path
import sys


sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from franka_vr.ui_events import QuestUIEventRepeater


def test_joystick_edge_and_hold_repeat():
    repeater = QuestUIEventRepeater()

    assert repeater.update((0.7, 0.0), False, 0.0) == ("right",)
    assert repeater.update((0.7, 0.0), False, 0.34) == ()
    assert repeater.update((0.7, 0.0), False, 0.35) == ("right",)
    assert repeater.update((0.7, 0.0), False, 0.49) == ()
    assert repeater.update((0.7, 0.0), False, 0.50) == ("right",)


def test_joystick_neutral_resets_and_activate_is_rising_edge_only():
    repeater = QuestUIEventRepeater()

    assert repeater.update((-0.7, 0.0), True, 0.0) == ("left", "activate")
    assert repeater.update((-0.7, 0.0), True, 0.1) == ()
    assert repeater.update((0.0, 0.0), False, 0.2) == ()
    assert repeater.update((-0.7, 0.0), False, 0.3) == ("left",)


def test_joystick_selects_dominant_axis_and_ignores_invalid_input():
    repeater = QuestUIEventRepeater()

    assert repeater.update((0.7, -0.9), False, 0.0) == ("down",)
    assert repeater.update((float("nan"), 0.9), False, 0.1) == ()
