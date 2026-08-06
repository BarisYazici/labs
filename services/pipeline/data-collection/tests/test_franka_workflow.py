from collections.abc import Callable
from unittest.mock import MagicMock

import pytest

from configs.station import StationConfig
from state_machine.franka_workflow import FrankaWorkflowStateMachine


def _make_ready_state_machine(
    station_config: StationConfig, publisher_count: int
) -> tuple[FrankaWorkflowStateMachine, MagicMock]:
    robot_service = MagicMock()
    robot_service.station_config = station_config
    robot_service.count_topic_publishers.return_value = publisher_count
    state_machine = FrankaWorkflowStateMachine(robot_service=robot_service)
    state_machine.get_ready()
    return state_machine, robot_service


def test_start_syncing_fails_fast_when_vr_leader_offline(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    state_machine, robot_service = _make_ready_state_machine(make_station_config("franka_vr"), publisher_count=0)

    with pytest.raises(RuntimeError, match=r"Leader device \(VR headset\) offline"):
        state_machine.start_syncing()

    # The transition must abort (state stays READY) and start_operating must never be sent.
    assert state_machine.current_state.name == "READY"
    assert all(
        call.args != ("start_operating",) for call in robot_service.trigger_controller_coordinator.call_args_list
    )
    robot_service.count_topic_publishers.assert_called_with("/fr3/leader/vr/cartesian_pose")


def test_start_syncing_error_names_gello_leader(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    state_machine, _ = _make_ready_state_machine(make_station_config("franka_gello"), publisher_count=0)

    with pytest.raises(RuntimeError, match=r"Leader device \(GELLO\) offline"):
        state_machine.start_syncing()


def test_start_syncing_proceeds_when_leader_online(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    state_machine, robot_service = _make_ready_state_machine(make_station_config("franka_vr"), publisher_count=1)

    state_machine.start_syncing()

    assert state_machine.current_state.name == "SYNCING"
    robot_service.trigger_controller_coordinator.assert_called_with("start_operating")


def _following_state_machine(station_config: StationConfig) -> FrankaWorkflowStateMachine:
    """A state machine driven all the way to FOLLOWING, as after a successful engage."""
    state_machine, _ = _make_ready_state_machine(station_config, publisher_count=1)
    state_machine.start_syncing()
    state_machine.start_following()
    return state_machine


def test_no_stop_reason_while_the_workflow_runs_normally(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    state_machine = _following_state_machine(make_station_config("franka_vr"))
    assert state_machine.current_state.name == "FOLLOWING"
    assert state_machine.last_stop_reason is None


def test_a_dropped_coordinator_records_why_the_whole_workflow_stopped(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    """One coordinator dropping forces the *whole* workflow down (by design on a duo
    rig). That used to be silent — COLLECT just saw the state fall back."""
    state_machine = _following_state_machine(make_station_config("franka_vr"))

    state_machine._on_follower_state_changed("right", "IDLE")

    assert state_machine.current_state.name == "IDLE"
    assert state_machine.last_stop_reason is not None
    assert "right" in state_machine.last_stop_reason
    assert "IDLE" in state_machine.last_stop_reason


def test_a_coordinator_dropping_to_ready_records_its_own_reason(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    state_machine = _following_state_machine(make_station_config("franka_vr"))

    state_machine._on_follower_state_changed("left", "READY")

    assert state_machine.current_state.name == "READY"
    assert "left" in state_machine.last_stop_reason
    assert "READY" in state_machine.last_stop_reason


def test_the_forced_transition_does_not_wipe_the_reason_it_just_set(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    """The forced recovery calls get_ready()/get_idle() itself; those must not be
    mistaken for the operator re-engaging and clear the reason on the way through."""
    state_machine = _following_state_machine(make_station_config("franka_vr"))

    state_machine._on_follower_state_changed("right", "READY")

    assert state_machine.last_stop_reason is not None
    assert state_machine._forcing is False


def test_engaging_again_clears_a_stale_stop_reason(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    state_machine = _following_state_machine(make_station_config("franka_vr"))
    state_machine._on_follower_state_changed("right", "IDLE")
    assert state_machine.last_stop_reason is not None

    state_machine.get_ready()
    assert state_machine.last_stop_reason is None


def test_the_reason_survives_a_forced_transition_that_itself_fails(
    make_station_config: Callable[[str], StationConfig],
) -> None:
    """The forced stop is exactly when the ROS calls are most likely to fail; the
    operator still needs to be told why teleoperation went away."""
    state_machine = _following_state_machine(make_station_config("franka_vr"))
    state_machine.robot_service.trigger_controller_coordinator.side_effect = RuntimeError("boom")

    state_machine._on_follower_state_changed("right", "IDLE")

    assert state_machine.last_stop_reason is not None
    assert "right" in state_machine.last_stop_reason
