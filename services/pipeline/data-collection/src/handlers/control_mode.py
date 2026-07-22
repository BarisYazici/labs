"""Runtime control-mode endpoints."""

from fastapi import APIRouter, Depends, HTTPException

from dependencies import get_control_mode_service
from models.control_mode import ControlModeRequest, ControlModeResponse
from services.control_mode import ControlModeConflict, ControlModeService

router = APIRouter()


@router.get("/api/v1/control-mode", response_model=ControlModeResponse)
def get_control_mode(
    service: ControlModeService = Depends(get_control_mode_service),
) -> ControlModeResponse:
    """Return the mux-authoritative control mode."""
    return service.status()


@router.post(
    "/api/v1/control-mode",
    response_model=ControlModeResponse,
    responses={409: {"description": "Mode transition conflicts with recording state"}},
)
def set_control_mode(
    request: ControlModeRequest,
    service: ControlModeService = Depends(get_control_mode_service),
) -> ControlModeResponse:
    """Safely select a runtime control mode."""
    try:
        return service.set_mode(request.mode)
    except ControlModeConflict as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(status_code=500, detail=str(exc)) from exc
