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
