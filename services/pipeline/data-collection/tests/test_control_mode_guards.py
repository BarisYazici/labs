from collections.abc import Callable
from unittest.mock import MagicMock
from uuid import uuid4

import pytest
from fastapi import HTTPException

from handlers.inference import start_inference
from handlers.recording import discard_recording, start_recording, stop_recording
from handlers.teleop import start_teleop
from services.control_mode import ControlModeConflict


@pytest.mark.parametrize(
    ("call", "operation"),
    [
        (
            lambda guard, service: start_teleop(teleop_service=service, control_mode_service=guard),
            "Start teleoperation",
        ),
        (
            lambda guard, service: start_recording(
                task_id=uuid4(), recording_service=service, control_mode_service=guard
            ),
            "Start recording",
        ),
        (
            lambda guard, service: start_inference(
                target="unit", task="pick", inference_service=service, control_mode_service=guard
            ),
            "Start inference",
        ),
    ],
)
def test_wrong_mode_guards_return_http_409(
    call: Callable[[MagicMock, MagicMock], object], operation: str
) -> None:
    guard = MagicMock()
    guard.run_guarded.side_effect = ControlModeConflict(f"{operation} blocked")
    guarded_service = MagicMock()

    with pytest.raises(HTTPException) as exc_info:
        call(guard, guarded_service)

    assert exc_info.value.status_code == 409
    assert operation in exc_info.value.detail
    guarded_service.assert_not_called()


@pytest.mark.parametrize(
    "call",
    [
        lambda guard, service: stop_recording(
            recording_service=service, control_mode_service=guard
        ),
        lambda guard, service: discard_recording(
            recording_service=service, control_mode_service=guard
        ),
    ],
)
def test_recording_cleanup_is_serialized_without_requiring_teleop_mode(
    call: Callable[[MagicMock, MagicMock], object],
) -> None:
    guard = MagicMock()
    guard.run_serialized.side_effect = lambda action: action()
    recording_service = MagicMock()

    call(guard, recording_service)

    guard.run_serialized.assert_called_once()
    guard.run_guarded.assert_not_called()
