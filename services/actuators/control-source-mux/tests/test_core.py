import pytest

from control_source_mux.core import ControlSourceMuxCore


Q = tuple(float(index) for index in range(7))
VR_Q = tuple(value + 0.1 for value in Q)
POLICY_Q = tuple(value + 0.2 for value in Q)


def _ready_vr(core, now=1.0):
    assert core.update_measured_q(Q)
    assert core.update_arm("vr", VR_Q, now)
    core.update_vr_engaged(False, now)
    assert core.select("vr", now) == (True, "")


def test_selection_requires_fresh_source_and_disengaged_vr():
    core = ControlSourceMuxCore()
    core.update_vr_engaged(False, 1.0)
    accepted, reason = core.select("vr", 1.0)
    assert not accepted
    assert "arm source" in reason

    core.update_arm("vr", VR_Q, 1.0)
    core.update_vr_engaged(True, 1.0)
    accepted, reason = core.select("vr", 1.0)
    assert not accepted
    assert "disengaged" in reason

    core.update_vr_engaged(False, 1.0)
    assert core.select("vr", 1.0) == (True, "")


def test_switch_holds_three_ticks_and_waits_for_post_switch_sample():
    core = ControlSourceMuxCore()
    _ready_vr(core)

    for _ in range(3):
        output = core.tick(1.1)
        assert output.state == "switching"
        assert output.arm == Q

    output = core.tick(1.1)
    assert output.state == "switching"
    assert "post-switch" in output.reason

    core.update_arm("vr", VR_Q, 1.2)
    output = core.tick(1.2)
    assert output.state == "active"
    assert output.arm == VR_Q


def test_stale_or_invalid_selected_source_falls_back_to_measured_hold():
    core = ControlSourceMuxCore()
    _ready_vr(core)
    core.update_arm("vr", VR_Q, 1.1)
    for _ in range(3):
        core.tick(1.1)

    stale = core.tick(1.7)
    assert stale.active_source == "vr"
    assert stale.state == "degraded"
    assert stale.arm == Q

    assert not core.update_arm("vr", [0.0] * 6 + [float("nan")], 1.8)
    invalid = core.tick(1.8)
    assert invalid.state == "degraded"
    assert invalid.arm == Q


def test_no_arm_target_before_first_finite_measured_q():
    core = ControlSourceMuxCore()
    assert core.tick(0.0).arm is None
    assert not core.update_measured_q([0.0] * 6)
    assert core.tick(0.1).arm is None


def test_gripper_retains_last_emitted_finite_command():
    core = ControlSourceMuxCore()
    _ready_vr(core)
    core.update_arm("vr", VR_Q, 1.1)
    core.update_gripper("vr", 0.4, 1.1)
    for _ in range(3):
        core.tick(1.1)

    live = core.tick(1.1)
    assert live.gripper == pytest.approx(0.4)

    assert not core.update_gripper("vr", 1.1, 1.2)
    retained = core.tick(1.2)
    assert retained.gripper == pytest.approx(0.4)

    core.update_gripper("vr", 0.7, 2.0)
    stale_arm_fresh_gripper = core.tick(2.0)
    assert stale_arm_fresh_gripper.state == "degraded"
    assert stale_arm_fresh_gripper.gripper == pytest.approx(0.7)


def test_policy_selection_uses_same_freshness_contract():
    core = ControlSourceMuxCore()
    core.update_measured_q(Q)
    core.update_arm("policy", POLICY_Q, 2.0)
    assert core.select("policy", 2.0) == (True, "")
    core.update_arm("policy", POLICY_Q, 2.1)
    for _ in range(3):
        assert core.tick(2.1).arm == Q
    assert core.tick(2.1).arm == POLICY_Q
