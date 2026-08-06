from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from franka_vr.lift_jog import CANCEL_COMMAND, LiftJogController, NO_COMMAND  # noqa: E402


def _ctl(**kw):
    return LiftJogController(**kw)


def test_neutral_stick_issues_nothing():
    assert _ctl().update(0.0, 0.25, False, True, 1.0) == NO_COMMAND


def test_inside_the_deadzone_issues_nothing():
    assert _ctl(deadzone=0.3).update(0.29, 0.25, False, True, 1.0) == NO_COMMAND


def test_stick_up_issues_a_lookahead_goal_above_the_current_position():
    cmd = _ctl(lookahead_m=0.04).update(1.0, 0.25, False, True, 1.0)
    assert cmd.kind == "goal"
    assert abs(cmd.position - 0.29) < 1e-9


def test_stick_down_issues_a_lookahead_goal_below_the_current_position():
    cmd = _ctl(lookahead_m=0.04).update(-1.0, 0.25, False, True, 1.0)
    assert cmd.kind == "goal"
    assert abs(cmd.position - 0.21) < 1e-9


def test_goal_velocity_scales_with_deflection():
    ctl = _ctl(deadzone=0.3, min_velocity=0.005, max_velocity=0.045)
    full = ctl.update(1.0, 0.25, False, True, 1.0)
    assert abs(full.velocity - 0.045) < 1e-9
    ctl.reset()
    # deflection 0.65 -> shaped 0.5 -> midpoint of [0.005, 0.045]
    half = ctl.update(0.65, 0.25, False, True, 10.0)
    assert abs(half.velocity - 0.025) < 1e-9


def test_no_new_goal_while_one_is_in_progress():
    """franka_spine_server REJECTS a goal while a motion is running."""
    ctl = _ctl()
    assert ctl.update(1.0, 0.25, False, True, 1.0).kind == "goal"
    assert ctl.update(1.0, 0.26, True, True, 1.5) == NO_COMMAND
    assert ctl.update(1.0, 0.27, True, True, 2.0) == NO_COMMAND


def test_release_cancels_an_in_flight_goal():
    ctl = _ctl()
    ctl.update(1.0, 0.25, False, True, 1.0)
    assert ctl.update(0.0, 0.26, True, True, 1.2) == CANCEL_COMMAND


def test_release_with_no_goal_in_flight_is_a_no_op():
    assert _ctl().update(0.0, 0.25, False, True, 1.0) == NO_COMMAND


def test_reversal_cancels_then_issues_the_opposite_goal():
    ctl = _ctl(lookahead_m=0.04, command_period_s=0.0)
    assert ctl.update(1.0, 0.25, False, True, 1.0).kind == "goal"
    assert ctl.update(-1.0, 0.26, True, True, 1.2) == CANCEL_COMMAND
    nxt = ctl.update(-1.0, 0.26, False, True, 1.4)      # cancel landed
    assert nxt.kind == "goal" and abs(nxt.position - 0.22) < 1e-9


def test_disabling_cancels_an_in_flight_goal():
    ctl = _ctl()
    ctl.update(1.0, 0.25, False, True, 1.0)
    assert ctl.update(1.0, 0.26, True, False, 1.2) == CANCEL_COMMAND


def test_disabled_with_no_goal_issues_nothing():
    assert _ctl().update(1.0, 0.25, False, False, 1.0) == NO_COMMAND


def test_targets_are_clamped_to_the_soft_limits():
    ctl = _ctl(lookahead_m=0.04, min_position_m=0.0, max_position_m=0.50)
    assert abs(ctl.update(1.0, 0.48, False, True, 1.0).position - 0.50) < 1e-9
    ctl.reset()
    assert abs(ctl.update(-1.0, 0.02, False, True, 10.0).position - 0.0) < 1e-9


def test_at_the_limit_no_goal_is_issued():
    ctl = _ctl(max_position_m=0.50, min_position_m=0.0)
    assert ctl.update(1.0, 0.50, False, True, 1.0) == NO_COMMAND
    ctl.reset()
    assert ctl.update(-1.0, 0.0, False, True, 10.0) == NO_COMMAND


def test_goal_rate_is_limited():
    ctl = _ctl(command_period_s=0.2)
    assert ctl.update(1.0, 0.25, False, True, 1.0).kind == "goal"
    assert ctl.update(1.0, 0.29, False, True, 1.1) == NO_COMMAND     # 0.1 s later
    assert ctl.update(1.0, 0.29, False, True, 1.25).kind == "goal"   # 0.25 s later


def test_missing_or_non_finite_position_issues_nothing():
    ctl = _ctl()
    for bad in (None, float("nan"), float("inf")):
        assert ctl.update(1.0, bad, False, True, 1.0) == NO_COMMAND


def test_non_finite_axis_reads_as_neutral():
    ctl = _ctl()
    assert ctl.update(float("nan"), 0.25, False, True, 1.0) == NO_COMMAND
    ctl.update(1.0, 0.25, False, True, 2.0)
    assert ctl.update(float("nan"), 0.26, True, True, 2.2) == CANCEL_COMMAND


def test_invalid_construction_is_rejected():
    with pytest.raises(ValueError):
        LiftJogController(min_velocity=0.05, max_velocity=0.01)
    with pytest.raises(ValueError):
        LiftJogController(min_position_m=0.5, max_position_m=0.1)
