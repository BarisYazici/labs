"""Implicit control-mode switching on the teleop / inference start-stop paths.

Starting teleop or inference must first select the corresponding mux source via
ControlModeService.set_mode (which safely tears down the other source); stopping
either must return the mux to IDLE. A blocked transition surfaces as HTTP 409.
"""

from unittest.mock import MagicMock

import pytest
from fastapi import HTTPException

from handlers.inference import start_inference, stop_inference
from handlers.teleop import start_teleop, stop_teleop
from models.control_mode import ControlMode
from services.control_mode import ControlModeConflict


def _passthrough_guard() -> MagicMock:
    guard = MagicMock()
    guard.run_guarded.side_effect = lambda _mode, _op, action: action()
    return guard


def test_start_teleop_selects_teleop_mode_before_starting_nodes() -> None:
    guard = _passthrough_guard()
    teleop = MagicMock()

    start_teleop(teleop_service=teleop, control_mode_service=guard)

    guard.set_mode.assert_called_once_with(ControlMode.TELEOP)
    teleop.start_teleop.assert_called_once()


def test_start_inference_selects_inference_mode_before_starting_policy() -> None:
    guard = _passthrough_guard()
    inference = MagicMock()

    start_inference(
        target="remote", task="pick", inference_service=inference, control_mode_service=guard
    )

    guard.set_mode.assert_called_once_with(ControlMode.INFERENCE)
    inference.start_inference.assert_called_once_with(target="remote", task="pick")


def test_stop_teleop_returns_mux_to_idle() -> None:
    guard = MagicMock()

    stop_teleop(control_mode_service=guard)

    guard.set_mode.assert_called_once_with(ControlMode.IDLE)


def test_stop_inference_returns_mux_to_idle() -> None:
    guard = MagicMock()

    stop_inference(control_mode_service=guard)

    guard.set_mode.assert_called_once_with(ControlMode.IDLE)


def test_cross_mode_start_switches_silently_without_409() -> None:
    # Contract: a cross-mode start (e.g. teleop while inference is active) does
    # NOT conflict — set_mode safely tears down the other source and the start
    # proceeds. The only 409 trigger is the recording/reviewing guard below.
    guard = _passthrough_guard()  # set_mode is a no-op success (silent switch)
    teleop = MagicMock()

    start_teleop(teleop_service=teleop, control_mode_service=guard)

    guard.set_mode.assert_called_once_with(ControlMode.TELEOP)
    teleop.start_teleop.assert_called_once()


def test_start_teleop_recording_conflict_is_409_and_does_not_start() -> None:
    # 409 only comes from the recording/reviewing guard inside set_mode.
    guard = MagicMock()
    guard.set_mode.side_effect = ControlModeConflict(
        "Cannot change control mode while recording state is RECORDING"
    )
    teleop = MagicMock()

    with pytest.raises(HTTPException) as exc_info:
        start_teleop(teleop_service=teleop, control_mode_service=guard)

    assert exc_info.value.status_code == 409
    assert "recording" in exc_info.value.detail.lower()
    guard.run_guarded.assert_not_called()
    teleop.start_teleop.assert_not_called()


def test_start_inference_recording_conflict_is_409_and_does_not_start() -> None:
    guard = MagicMock()
    guard.set_mode.side_effect = ControlModeConflict(
        "Cannot change control mode while recording state is REVIEWING"
    )
    inference = MagicMock()

    with pytest.raises(HTTPException) as exc_info:
        start_inference(
            target="remote", task="pick", inference_service=inference, control_mode_service=guard
        )

    assert exc_info.value.status_code == 409
    guard.run_guarded.assert_not_called()
    inference.start_inference.assert_not_called()


def test_start_teleop_rolls_mux_to_idle_when_node_startup_fails() -> None:
    # set_mode(TELEOP) succeeds (mux armed), but starting the nodes fails: the
    # handler must fail closed by returning the mux to idle before surfacing 500.
    guard = MagicMock()
    guard.run_guarded.side_effect = RuntimeError("teleop node startup failed")
    teleop = MagicMock()

    with pytest.raises(HTTPException) as exc_info:
        start_teleop(teleop_service=teleop, control_mode_service=guard)

    assert exc_info.value.status_code == 500
    guard.set_mode.assert_any_call(ControlMode.TELEOP)
    guard.set_mode.assert_any_call(ControlMode.IDLE)


def test_start_inference_rolls_mux_to_idle_when_policy_startup_fails() -> None:
    guard = MagicMock()
    guard.run_guarded.side_effect = RuntimeError("start_policy failed")
    inference = MagicMock()

    with pytest.raises(HTTPException) as exc_info:
        start_inference(
            target="remote", task="pick", inference_service=inference, control_mode_service=guard
        )

    assert exc_info.value.status_code == 500
    guard.set_mode.assert_any_call(ControlMode.INFERENCE)
    guard.set_mode.assert_any_call(ControlMode.IDLE)
