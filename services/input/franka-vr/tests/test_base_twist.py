from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from franka_vr.base_twist import (  # noqa: E402
    BaseTwist,
    BaseTwistMapper,
    gate_open,
    worst_stick_age_s,
)


def _settled(mapper, right, left, *, ticks=200, start=0.0, dt=1 / 15.0):
    """Run enough ticks that the slew limiter has reached the commanded target."""
    out = BaseTwist(0.0, 0.0, 0.0)
    t = start
    for _ in range(ticks):
        t += dt
        out = mapper.update(right, left, True, 0.0, t)
    return out


def test_neutral_sticks_command_zero_twist():
    m = BaseTwistMapper()
    assert _settled(m, (0.0, 0.0), (0.0, 0.0)) == BaseTwist(0.0, 0.0, 0.0)


def test_inside_the_deadzone_commands_zero_twist():
    m = BaseTwistMapper(deadzone=0.3)
    assert _settled(m, (0.29, 0.29), (0.29, 0.0)) == BaseTwist(0.0, 0.0, 0.0)


def test_right_stick_forward_drives_the_base_forward():
    out = _settled(BaseTwistMapper(), (0.0, 1.0), (0.0, 0.0))
    assert out.vx == 0.3 and out.vy == 0.0 and out.wz == 0.0


def test_right_stick_back_drives_the_base_backward():
    out = _settled(BaseTwistMapper(), (0.0, -1.0), (0.0, 0.0))
    assert out.vx == -0.3


def test_right_stick_right_strafes_right_which_is_negative_ros_y():
    out = _settled(BaseTwistMapper(), (1.0, 0.0), (0.0, 0.0))
    assert out.vy == -0.3 and out.vx == 0.0


def test_left_stick_right_turns_right_which_is_negative_ros_wz():
    out = _settled(BaseTwistMapper(), (0.0, 0.0), (1.0, 0.0))
    assert out.wz == -0.5 and out.vx == 0.0 and out.vy == 0.0


def test_left_stick_y_is_not_used_by_the_base_it_belongs_to_the_lift():
    out = _settled(BaseTwistMapper(), (0.0, 0.0), (0.0, 1.0))
    assert out == BaseTwist(0.0, 0.0, 0.0)


def test_deflection_is_rescaled_from_the_deadzone_edge():
    # deadzone 0.3, deflection 0.65 -> (0.65-0.3)/(1-0.3) = 0.5 -> half of max_vx
    out = _settled(BaseTwistMapper(deadzone=0.3, max_vx=0.3), (0.0, 0.65), (0.0, 0.0))
    assert abs(out.vx - 0.15) < 1e-9


def test_slew_limit_caps_the_per_tick_linear_change():
    m = BaseTwistMapper(accel_limit_linear=0.5)
    m.update((0.0, 1.0), (0.0, 0.0), True, 0.0, 0.0)          # seeds the clock, dt == 0
    out = m.update((0.0, 1.0), (0.0, 0.0), True, 0.0, 1 / 15.0)
    assert abs(out.vx - 0.5 / 15.0) < 1e-9                     # 0.0333 m/s, not 0.3


def test_slew_limit_caps_the_per_tick_angular_change():
    m = BaseTwistMapper(accel_limit_angular=1.0)
    m.update((0.0, 0.0), (1.0, 0.0), True, 0.0, 0.0)
    out = m.update((0.0, 0.0), (1.0, 0.0), True, 0.0, 1 / 15.0)
    assert abs(out.wz + 1.0 / 15.0) < 1e-9                     # negative: stick right


def test_disabled_commands_zero_immediately_and_forgets_the_ramp():
    m = BaseTwistMapper()
    moving = _settled(m, (0.0, 1.0), (0.0, 0.0))
    assert moving.vx == 0.3
    stopped = m.update((0.0, 1.0), (0.0, 0.0), False, 0.0, 100.0)
    assert stopped == BaseTwist(0.0, 0.0, 0.0)
    # re-enabling ramps from zero again, it does not jump back to 0.3
    resumed = m.update((0.0, 1.0), (0.0, 0.0), True, 0.0, 100.0 + 1 / 15.0)
    assert abs(resumed.vx - 0.5 / 15.0) < 1e-9


def test_stale_input_commands_zero_even_while_enabled():
    m = BaseTwistMapper(input_timeout_s=0.3)
    _settled(m, (0.0, 1.0), (0.0, 0.0))
    assert m.update((0.0, 1.0), (0.0, 0.0), True, 0.31, 200.0) == BaseTwist(0.0, 0.0, 0.0)


def test_invalid_stick_readings_command_zero():
    m = BaseTwistMapper()
    for bad in (None, (), (0.5,), ("a", "b"), (float("nan"), 0.0), (0.0, float("inf"))):
        assert m.update(bad, (0.0, 0.0), True, 0.0, 1.0) == BaseTwist(0.0, 0.0, 0.0)
        assert m.update((0.0, 0.0), bad, True, 0.0, 1.0) == BaseTwist(0.0, 0.0, 0.0)


def test_a_long_gap_between_ticks_does_not_produce_a_giant_slew_step():
    m = BaseTwistMapper(accel_limit_linear=0.5)
    m.update((0.0, 1.0), (0.0, 0.0), True, 0.0, 0.0)
    out = m.update((0.0, 1.0), (0.0, 0.0), True, 0.0, 60.0)   # 60 s gap
    assert abs(out.vx - 0.5 * 0.5) < 1e-9                      # dt clamped to 0.5 s


def test_out_of_range_axes_are_clipped_not_amplified():
    out = _settled(BaseTwistMapper(), (0.0, 5.0), (0.0, 0.0))
    assert out.vx == 0.3


# --------------------------------------------------------------- gate ----
def test_no_configured_gate_means_ungated():
    # Phase-1 base-only bring-up: there is no coordinator to gate on.
    assert gate_open([], now=100.0) is True


def test_gate_opens_only_when_every_coordinator_is_following():
    assert gate_open([("FOLLOWING", 100.0), ("FOLLOWING", 100.0)], now=100.0) is True


def test_a_single_non_following_coordinator_closes_the_gate():
    # SAFETY: all(), not any(). One faulted arm must stop the base.
    assert gate_open([("FOLLOWING", 100.0), ("FAULT_HOLD", 100.0)], now=100.0) is False
    assert gate_open([("READY", 100.0), ("FOLLOWING", 100.0)], now=100.0) is False
    assert gate_open([("IDLE", 100.0), ("IDLE", 100.0)], now=100.0) is False


def test_a_stale_gate_message_closes_the_gate():
    # SAFETY: ~/state is TRANSIENT_LOCAL, so a dead coordinator's last latched
    # FOLLOWING stays readable forever. It must NOT keep the base drivable.
    assert gate_open([("FOLLOWING", 100.0)], now=100.9) is True     # 0.9 s old, fresh
    assert gate_open([("FOLLOWING", 100.0)], now=101.1) is False    # 1.1 s old, aged out
    assert gate_open([("FOLLOWING", 100.0), ("FOLLOWING", 90.0)], now=101.0) is False


def test_a_never_received_gate_topic_closes_the_gate():
    assert gate_open([("UNKNOWN", float("-inf"))], now=100.0) is False


# ------------------------------------------------------- stick staleness ----
def _info(on=True, stamp=100.0):
    return {"controller_on": on, "stamp": stamp}


def test_worst_stick_age_is_the_max_across_readers():
    assert worst_stick_age_s([_info(stamp=99.8), _info(stamp=99.5)], now=100.0) == 0.5


def test_a_controller_that_went_off_is_infinitely_stale():
    assert worst_stick_age_s([_info(), _info(on=False)], now=100.0) == float("inf")


def test_a_missing_or_bogus_stamp_is_infinitely_stale():
    for bad in (None, "x", float("nan"), 0.0, -1.0):
        assert worst_stick_age_s([{"controller_on": True, "stamp": bad}], now=100.0) == float("inf")
    assert worst_stick_age_s([{"controller_on": True}], now=100.0) == float("inf")


def test_no_readers_at_all_is_infinitely_stale():
    assert worst_stick_age_s([], now=100.0) == float("inf")


def test_a_stale_reader_zeroes_the_twist_through_the_mapper():
    m = BaseTwistMapper(input_timeout_s=0.3)
    _settled(m, (0.0, 1.0), (0.0, 0.0))
    age = worst_stick_age_s([_info(stamp=99.0)], now=100.0)   # 1.0 s
    assert m.update((0.0, 1.0), (0.0, 0.0), True, age, 200.0) == BaseTwist(0.0, 0.0, 0.0)
