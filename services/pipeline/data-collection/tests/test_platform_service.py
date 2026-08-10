import threading
import time

import pytest

from configs.station import StationConfig
from models.platform import PlatformStatus
from services.platform import PlatformService, SpineReading, SpineTransition
from services.platform_registry import build_platform_registry


def make_registry(
    arms=("left", "right"),
    spine=True,
    base=True,
    inference=False,
    controller_manager_namespace=None,
    robot_state_broadcaster=None,
    hardware_component=None,
):
    teleop_robots = [
        {
            "id": f"{name}_arm",
            "type": "TELEOP_ROBOT",
            "config": {
                "namespace": name,
                "ros_message_type": "geometry_msgs/PoseStamped",
                "leader_topic": f"/{name}/leader/vr/cartesian_pose",
                "leader_device": "franka_vr",
                "follower_topic": f"/{name}/follower/vr/cartesian_pose",
                "follower_device": "franka_fr3",
            },
        }
        for name in arms
    ]
    embodiment = {"teleop_robots": teleop_robots}
    platform = {"spine": spine, "base": base, "inference": inference}
    # Omitted (not None-valued) so the schema defaults apply — passing None would fail
    # validation and would not exercise the fr3_droid "no layout keys declared" path.
    if controller_manager_namespace is not None:
        platform["controller_manager_namespace"] = controller_manager_namespace
    if robot_state_broadcaster is not None:
        platform["robot_state_broadcaster"] = robot_state_broadcaster
    if hardware_component is not None:
        platform["hardware_component"] = hardware_component
    embodiment["platform"] = platform
    return build_platform_registry(
        StationConfig(metadata={"station_id": "t"}, embodiment=embodiment)
    )


class FakeArm:
    def __init__(  # noqa: PLR0913
        self,
        state="IDLE",
        source="idle",
        status="active_source=idle state=idle",
        raises=None,
        hardware_state="active",
        hardware_activation="ok",
    ):
        self.state, self.source, self.status_text, self.raises = state, source, status, raises
        # hardware_activation: "ok" -> activating lands in active; "stuck" -> the call
        # succeeds but the component stays where it was (ok=true, still not active);
        # "refuse" -> the set_hardware_component_state call itself fails.
        self.hardware_state, self.hardware_activation = hardware_state, hardware_activation
        self.calls: list[str] = []

    def coordinator_state(self):
        if self.raises == "state":
            raise RuntimeError("controller_coordinator/state: no data (timeout)")
        return self.state

    def trigger(self, action):
        self.calls.append(action)
        if self.raises == action:
            raise RuntimeError(f"{action} timed out")
        if action == "get_ready":
            self.state = "READY"
        elif action == "start_operating":
            self.state = "FOLLOWING"
        elif action == "stop":
            self.state = "IDLE"

    def wait_for_state(self, expected, timeout_s):
        self.calls.append(f"wait:{sorted(expected)}")
        if self.state not in expected:
            raise RuntimeError(f"state is {self.state}, expected one of {sorted(expected)}")

    def get_active_source(self):
        if self.raises == "mux_get":
            raise RuntimeError("mux get_parameters timed out")
        return self.source

    def set_active_source(self, source):
        self.calls.append(f"mux:{source}")
        if self.raises == "mux_set":
            raise RuntimeError("mux rejected active_source (VR engaged)")
        self.source = source

    def mux_status(self):
        return self.status_text

    def hardware_component_state(self):
        self.calls.append("hw:state")
        if self.raises == "hw_state":
            raise RuntimeError("list_hardware_components: service unavailable (/controller_manager)")
        return self.hardware_state

    def activate_hardware_component(self):
        self.calls.append("hw:activate")
        if self.hardware_activation == "refuse":
            raise RuntimeError("set_hardware_component_state refused 'left_FrankaHardwareInterface' -> active")
        if self.hardware_activation == "ok":
            self.hardware_state = "active"


class FakeSpine:
    def __init__(
        self,
        state="SwitchedOn",
        position=0.25,
        raises=None,
        success=True,
        switch_on_success=True,
        switch_on_message="ok",
        fault_reset_success=True,
        fault_reset_message="cleared",
    ):
        self.state, self.position, self.raises, self.success = state, position, raises, success
        self.switch_on_success, self.switch_on_message = switch_on_success, switch_on_message
        self.fault_reset_success, self.fault_reset_message = fault_reset_success, fault_reset_message
        self.calls: list[str] = []

    def get_state(self):
        self.calls.append("get_state")
        if self.raises == "get_state":
            raise RuntimeError("service call timed out")
        return SpineReading(state=self.state, error_code="", error_description="", success=self.success)

    def get_position_m(self):
        self.calls.append("get_position")
        if self.raises == "get_position":
            raise RuntimeError("service call timed out")
        return self.position

    def switch_on(self):
        self.calls.append("switch_on")
        if self.raises == "switch_on":
            raise RuntimeError("service call timed out")
        if self.switch_on_success:
            self.state = "SwitchedOn"
        return SpineTransition(state=self.state, success=self.switch_on_success, message=self.switch_on_message)

    def fault_reset(self):
        self.calls.append("fault_reset")
        if self.raises == "fault_reset":
            raise RuntimeError("service call timed out")
        if self.fault_reset_success:
            self.state = "SwitchedOff"
        return SpineTransition(
            state=self.state, success=self.fault_reset_success, message=self.fault_reset_message
        )


class FakeBase:
    def __init__(self, twist_age=0.05, odom_age=0.02, raises=False):
        self.twist_age, self.odom_age, self.raises = twist_age, odom_age, raises

    def last_twist_age_s(self):
        if self.raises:
            raise RuntimeError("no publisher on /swerve_drive_controller/cmd_vel_out")
        return self.twist_age

    def last_odom_age_s(self):
        if self.raises:
            raise RuntimeError("no publisher on /swerve_drive_controller/odom")
        return self.odom_age


def make_service(arms=None, spine=None, base=None, registry=None):
    registry = registry or make_registry()
    arms = arms if arms is not None else {name: FakeArm() for name in registry.arm_names}
    return PlatformService(
        registry=registry,
        arm_clients=arms,
        spine_client=spine if spine is not None else (FakeSpine() if registry.has_spine else None),
        base_client=base if base is not None else (FakeBase() if registry.has_base else None),
    )


def test_status_reports_every_declared_unit():
    service = make_service()
    status = service.status()
    assert isinstance(status, PlatformStatus)
    assert list(status.arms) == ["left", "right"]
    assert status.spine is not None and status.spine.state == "SwitchedOn"
    assert status.spine.position_mm == pytest.approx(250.0)
    assert status.spine.ros_reachable is True
    assert status.base is not None and status.base.alive is True
    assert status.inference_enabled is False


def test_status_omits_spine_and_base_when_not_declared():
    registry = make_registry(arms=("fr3",), spine=False, base=False, inference=True)
    service = make_service(arms={"fr3": FakeArm()}, spine=None, base=None, registry=registry)
    status = service.status()
    assert list(status.arms) == ["fr3"]
    assert status.spine is None
    assert status.base is None
    assert status.inference_enabled is True


def test_one_broken_arm_never_faults_the_other_units():
    arms = {"left": FakeArm(state="FOLLOWING", source="vr"), "right": FakeArm(raises="state")}
    service = make_service(arms=arms)
    status = service.status()
    assert status.arms["left"].coordinator_state == "FOLLOWING"
    assert status.arms["left"].error is None
    assert status.arms["right"].error is not None
    assert "controller_coordinator/state" in status.arms["right"].error
    assert status.spine is not None and status.spine.error is None


def test_spine_ros_timeout_is_distinct_from_faulted():
    service = make_service(spine=FakeSpine(raises="get_state"))
    status = service.status()
    assert status.spine is not None
    assert status.spine.ros_reachable is False
    assert status.spine.state == "UNKNOWN"
    assert "ROS services unreachable" in status.spine.error
    assert "REST" in status.spine.error  # points the operator at the working surface


def test_spine_fault_state_is_reported_with_ros_reachable_true():
    service = make_service(spine=FakeSpine(state="Fault"))
    status = service.status()
    assert status.spine.state == "Fault"
    assert status.spine.ros_reachable is True
    assert status.spine.error is None


def test_base_goes_stale_when_no_message_is_fresh():
    service = make_service(base=FakeBase(twist_age=9.0, odom_age=9.0))
    status = service.status()
    assert status.base.alive is False
    assert status.base.last_odom_age_s == pytest.approx(9.0)


def test_base_client_failure_is_reported_per_unit():
    service = make_service(base=FakeBase(raises=True))
    status = service.status()
    assert status.base.alive is False
    assert "swerve_drive_controller" in status.base.error
    assert list(service.status().arms) == ["left", "right"]  # other units unaffected


def test_engage_runs_the_engage_sh_sequence_in_order():
    arm = FakeArm(state="IDLE", source="idle")
    service = make_service(arms={"left": arm, "right": FakeArm()})
    result = service.engage_arm("left")
    assert result.status == "success"
    assert [step.step for step in result.steps] == [
        "get_ready", "wait_ready", "start_operating", "wait_following", "select_vr",
    ]
    assert all(step.ok for step in result.steps)
    assert arm.calls == [
        "get_ready", "wait:['READY']", "start_operating",
        "wait:['FOLLOWING']", "mux:vr",
    ]


def test_engage_from_ready_skips_get_ready_and_wait_ready():
    # transition_to_ready() only succeeds from IDLE; an arm already READY must
    # enter the sequence at start_operating, not re-issue get_ready.
    arm = FakeArm(state="READY", source="idle")
    service = make_service(arms={"left": arm, "right": FakeArm()})
    result = service.engage_arm("left")
    assert result.status == "success"
    assert [step.step for step in result.steps] == ["start_operating", "wait_following", "select_vr"]
    assert arm.calls == ["start_operating", "wait:['FOLLOWING']", "mux:vr"]


def test_engage_from_syncing_skips_get_ready_and_wait_ready():
    # start_operating() no-ops (returns success, no state change) when called from
    # SYNCING per the coordinator C++; the call list is still correct here because
    # the sequence only cares that get_ready/wait_ready are skipped for SYNCING too.
    arm = FakeArm(state="SYNCING", source="idle")
    service = make_service(arms={"left": arm, "right": FakeArm()})
    result = service.engage_arm("left")
    assert result.status == "success"
    assert [step.step for step in result.steps] == ["start_operating", "wait_following", "select_vr"]
    assert arm.calls == ["start_operating", "wait:['FOLLOWING']", "mux:vr"]


def test_engage_is_idempotent_when_already_following_on_vr():
    arm = FakeArm(state="FOLLOWING", source="vr")
    service = make_service(arms={"left": arm, "right": FakeArm()})
    result = service.engage_arm("left")
    assert result.status == "success"
    assert [step.step for step in result.steps] == ["already_engaged"]
    assert arm.calls == []  # no Trigger calls re-issued


def test_engage_following_but_idle_mux_only_reselects_vr():
    arm = FakeArm(state="FOLLOWING", source="idle")
    service = make_service(arms={"left": arm, "right": FakeArm()})
    result = service.engage_arm("left")
    assert result.status == "success"
    assert [step.step for step in result.steps] == ["select_vr"]
    assert arm.calls == ["mux:vr"]


def test_engage_refuses_to_run_blind_when_the_coordinator_state_is_unreadable():
    # The coordinator rejects get_ready from every non-IDLE state (success=false, no
    # state change), so guessing from an unseeded /state latch produces a misleading
    # "get_ready failed". Report the real cause and touch nothing.
    arm = FakeArm(state="IDLE", raises="state")
    service = make_service(arms={"left": arm, "right": FakeArm()})
    result = service.engage_arm("left")
    assert result.status == "error"
    assert [step.step for step in result.steps] == ["read_state"]
    assert "coordinator state unreadable" in result.message
    assert arm.calls == []  # no trigger, no wait, no mux write


def test_engage_reports_which_step_failed():
    arm = FakeArm(state="IDLE", raises="start_operating")
    service = make_service(arms={"left": arm, "right": FakeArm()})
    result = service.engage_arm("left")
    assert result.status == "error"
    failed = [step for step in result.steps if not step.ok]
    assert len(failed) == 1
    assert failed[0].step == "start_operating"
    assert "timed out" in failed[0].detail
    assert "start_operating" in result.message


def test_engage_reports_a_mux_rejection_distinctly():
    arm = FakeArm(state="IDLE", raises="mux_set")
    service = make_service(arms={"left": arm, "right": FakeArm()})
    result = service.engage_arm("left")
    assert result.status == "error"
    assert result.steps[-1].step == "select_vr"
    assert "VR engaged" in result.steps[-1].detail


def test_stop_calls_the_coordinator_stop_service():
    arm = FakeArm(state="FOLLOWING", source="vr")
    service = make_service(arms={"left": arm, "right": FakeArm()})
    result = service.stop_arm("left")
    assert result.status == "success"
    assert [step.step for step in result.steps] == ["stop"]
    assert arm.calls == ["stop"]


def test_actions_on_an_unknown_arm_raise_unknown_unit():
    from services.platform_registry import UnknownUnitError

    service = make_service()
    with pytest.raises(UnknownUnitError):
        service.engage_arm("middle")


def test_engage_serializes_per_arm_so_a_concurrent_call_sees_the_finished_state():
    """Two concurrent engage_arm("left") calls must not interleave.

    Without a lock held across the whole read-state -> sequence span, a second
    call can read the coordinator's transitional (pre-FOLLOWING) state while a
    first call is mid-sequence, then drive get_ready into a spurious rejection
    (the coordinator only accepts get_ready from IDLE). With the per-arm lock,
    whichever call runs second only starts after the first has fully committed
    the arm to FOLLOWING/vr, so it always resolves as the idempotent no-op —
    mirroring test_concurrent_transitions_are_serialized's structure in
    test_control_mode_service.py: widen the race window with a sleep inside the
    action under test, run both concurrently, and assert an order-independent
    property of the outcome rather than depending on which thread wins.
    """
    arm = FakeArm(state="IDLE", source="idle")
    original_trigger = arm.trigger

    def slow_trigger(action):
        if action == "get_ready":
            time.sleep(0.05)
        original_trigger(action)

    arm.trigger = slow_trigger  # type: ignore[method-assign]

    service = make_service(arms={"left": arm, "right": FakeArm()})
    results: list = [None, None]

    def run(i):
        results[i] = service.engage_arm("left")

    threads = [threading.Thread(target=run, args=(i,)) for i in range(2)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=5.0)

    assert all(result is not None for result in results)
    assert all(result.status == "success" for result in results)
    step_lists = sorted(tuple(step.step for step in result.steps) for result in results)
    full_sequence = ("get_ready", "wait_ready", "start_operating", "wait_following", "select_vr")
    already_engaged = ("already_engaged",)
    assert step_lists == sorted([full_sequence, already_engaged])
    # The winner ran the sequence exactly once; the loser issued no ROS calls at all.
    assert arm.calls == ["get_ready", "wait:['READY']", "start_operating", "wait:['FOLLOWING']", "mux:vr"]


def test_fault_reset_runs_stop_then_the_full_engage_sequence():
    arm = FakeArm(state="FOLLOWING", source="idle")
    service = make_service(arms={"left": arm, "right": FakeArm()})
    result = service.fault_reset_arm("left")
    assert result.status == "success"
    assert [step.step for step in result.steps] == [
        "stop", "get_ready", "wait_ready", "start_operating", "wait_following", "select_vr",
    ]
    assert arm.calls == [
        "stop", "get_ready", "wait:['READY']", "start_operating",
        "wait:['FOLLOWING']", "mux:vr",
    ]


def test_fault_reset_is_not_short_circuited_by_a_following_arm():
    # A latched FAULT_HOLD can coexist with a FOLLOWING coordinator state, so
    # fault-reset must always re-cycle the controller — unlike engage.
    arm = FakeArm(state="FOLLOWING", source="vr")
    service = make_service(arms={"left": arm, "right": FakeArm()})
    result = service.fault_reset_arm("left")
    assert [step.step for step in result.steps][0] == "stop"
    assert "already_engaged" not in [step.step for step in result.steps]


def test_fault_reset_names_the_failing_step():
    arm = FakeArm(state="FOLLOWING", raises="get_ready")
    service = make_service(arms={"left": arm, "right": FakeArm()})
    result = service.fault_reset_arm("left")
    assert result.status == "error"
    assert [step.step for step in result.steps] == ["stop", "get_ready"]
    assert result.steps[-1].ok is False


def _mobile_registry():
    """fr3_mobile_duo's layout: one root CM, per-arm prefixed hardware components."""
    return make_registry(
        controller_manager_namespace="/controller_manager",
        robot_state_broadcaster="{arm}_franka_robot_state_broadcaster",
        hardware_component="{arm}_FrankaHardwareInterface",
    )


def test_fault_reset_reactivates_a_deactivated_hardware_component_before_the_cycle():
    # A libfranka reflex makes read() return ERROR, so the controller_manager
    # deactivates the whole hardware component; until it is active again every
    # controller switch below fails on "command interface ... is not available".
    arm = FakeArm(state="FOLLOWING", hardware_state="inactive")
    service = make_service(
        arms={"left": arm, "right": FakeArm()}, registry=_mobile_registry()
    )
    result = service.fault_reset_arm("left")
    assert result.status == "success"
    assert [step.step for step in result.steps] == [
        "activate_hardware", "stop", "get_ready", "wait_ready", "start_operating",
        "wait_following", "select_vr",
    ]
    # Activated first, then confirmed active, and only then the coordinator cycle.
    assert arm.calls == [
        "hw:state", "hw:activate", "hw:state",
        "stop", "get_ready", "wait:['READY']", "start_operating", "wait:['FOLLOWING']", "mux:vr",
    ]
    assert arm.hardware_state == "active"


def test_fault_reset_does_not_touch_an_already_active_hardware_component():
    arm = FakeArm(state="FOLLOWING", hardware_state="active")
    service = make_service(
        arms={"left": arm, "right": FakeArm()}, registry=_mobile_registry()
    )
    result = service.fault_reset_arm("left")
    assert result.status == "success"
    assert result.steps[0].step == "activate_hardware"
    # Idempotent: the state is read, no set_hardware_component_state call is issued.
    assert "hw:activate" not in arm.calls
    assert arm.calls[0] == "hw:state"


def test_fault_reset_surfaces_a_refused_hardware_activation_and_stops_there():
    arm = FakeArm(state="FOLLOWING", hardware_state="inactive", hardware_activation="refuse")
    service = make_service(
        arms={"left": arm, "right": FakeArm()}, registry=_mobile_registry()
    )
    result = service.fault_reset_arm("left")
    assert result.status == "error"
    # Fails loudly at the named step; the coordinator cycle that could never have
    # succeeded is never attempted (no silent retry loop).
    assert [step.step for step in result.steps] == ["activate_hardware"]
    assert result.steps[-1].ok is False
    assert "left_FrankaHardwareInterface" in result.message
    assert "command interface" in result.message
    assert arm.calls == ["hw:state", "hw:activate"]


def test_fault_reset_fails_when_the_component_stays_inactive_despite_a_successful_call():
    # set_hardware_component_state can report ok while the component lands somewhere
    # other than active; the command interfaces are still missing, so this must fail.
    arm = FakeArm(state="FOLLOWING", hardware_state="unconfigured", hardware_activation="stuck")
    service = make_service(
        arms={"left": arm, "right": FakeArm()}, registry=_mobile_registry()
    )
    result = service.fault_reset_arm("left")
    assert result.status == "error"
    assert [step.step for step in result.steps] == ["activate_hardware"]
    assert "still 'unconfigured'" in result.steps[-1].detail
    assert arm.calls == ["hw:state", "hw:activate", "hw:state"]


def test_fault_reset_surfaces_an_unreadable_hardware_component_state():
    arm = FakeArm(state="FOLLOWING", hardware_state="inactive", raises="hw_state")
    service = make_service(
        arms={"left": arm, "right": FakeArm()}, registry=_mobile_registry()
    )
    result = service.fault_reset_arm("left")
    assert result.status == "error"
    assert [step.step for step in result.steps] == ["activate_hardware"]
    assert "list_hardware_components" in result.steps[-1].detail


def test_fault_reset_skips_the_hardware_step_when_no_component_is_declared():
    """fr3_droid declares no platform.hardware_component -- behaviour unchanged."""
    arm = FakeArm(state="FOLLOWING", hardware_state="inactive")
    service = make_service(arms={"left": arm, "right": FakeArm()})
    result = service.fault_reset_arm("left")
    assert result.status == "success"
    assert [step.step for step in result.steps] == [
        "stop", "get_ready", "wait_ready", "start_operating", "wait_following", "select_vr",
    ]
    assert not any(call.startswith("hw:") for call in arm.calls)


def test_engage_and_stop_never_touch_the_hardware_component():
    # Only fault-reset owns hardware recovery: engage/stop stay the cheap, frequent
    # operator paths and must not add controller_manager round-trips.
    registry = _mobile_registry()
    engaged = FakeArm(state="IDLE", hardware_state="inactive")
    service = make_service(arms={"left": engaged, "right": FakeArm()}, registry=registry)
    service.engage_arm("left")
    service.stop_arm("left")
    assert not any(call.startswith("hw:") for call in engaged.calls)


def test_spine_switch_on_calls_the_service():
    spine = FakeSpine(state="SwitchedOff")
    service = make_service(spine=spine)
    result = service.spine_switch_on()
    assert result.status == "success"
    assert result.unit == "spine"
    assert [step.step for step in result.steps] == ["switch_on"]
    assert spine.calls == ["switch_on"]


def test_spine_fault_reset_mirrors_fault_reset_sh_then_confirms():
    spine = FakeSpine(state="Fault")
    service = make_service(spine=spine)
    result = service.spine_fault_reset()
    assert result.status == "success"
    assert [step.step for step in result.steps] == ["fault_reset", "switch_on", "get_state"]
    assert spine.calls == ["fault_reset", "switch_on", "get_state"]
    assert "SwitchedOn" in result.message


def test_spine_action_reports_a_ros_timeout_as_the_failing_step():
    service = make_service(spine=FakeSpine(raises="switch_on"))
    result = service.spine_switch_on()
    assert result.status == "error"
    assert result.steps[-1].step == "switch_on"
    assert "timed out" in result.steps[-1].detail
    assert "REST" in result.message  # the split-brain hint travels with the failure


def test_spine_actions_raise_when_no_spine_is_declared():
    from services.platform import SpineNotDeclaredError

    registry = make_registry(arms=("fr3",), spine=False, base=False, inference=True)
    service = make_service(arms={"fr3": FakeArm()}, spine=None, base=None, registry=registry)
    with pytest.raises(SpineNotDeclaredError):
        service.spine_switch_on()


def test_spine_switch_on_reports_a_rejected_transition_as_the_failing_step():
    spine = FakeSpine(state="Fault", switch_on_success=False, switch_on_message="interlock engaged")
    service = make_service(spine=spine)
    result = service.spine_switch_on()
    assert result.status == "error"
    assert result.steps[-1].step == "switch_on"
    assert "interlock engaged" in result.steps[-1].detail
    assert "REST" in result.message  # the split-brain hint travels with the failure


def test_spine_fault_reset_reports_a_rejected_switch_on_step():
    spine = FakeSpine(state="Fault", switch_on_success=False, switch_on_message="interlock engaged")
    service = make_service(spine=spine)
    result = service.spine_fault_reset()
    assert result.status == "error"
    assert [step.step for step in result.steps] == ["fault_reset", "switch_on"]
    assert result.steps[-1].step == "switch_on"
    assert "interlock engaged" in result.steps[-1].detail
    assert "REST" in result.message


def test_spine_fault_reset_reports_a_rejected_fault_reset_step():
    spine = FakeSpine(state="Fault", fault_reset_success=False, fault_reset_message="fault still latched")
    service = make_service(spine=spine)
    result = service.spine_fault_reset()
    assert result.status == "error"
    assert [step.step for step in result.steps] == ["fault_reset"]
    assert "fault still latched" in result.steps[-1].detail
    assert "REST" in result.message
