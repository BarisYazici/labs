"""Teleoperation endpoints handler.

This module provides endpoints to control teleoperation of the robot.
"""

import contextlib

from fastapi import APIRouter, Depends, HTTPException
from loguru import logger

from dependencies import get_control_mode_service, get_teleop_service
from models.control_mode import ControlMode
from models.teleop import TeleopResponse, TeleopStatusResponse
from services.control_mode import ControlModeConflict, ControlModeService
from services.teleop import TeleopService

router: APIRouter = APIRouter()


@router.post(
    "/api/v1/teleop/start",
    response_model=TeleopResponse,
    responses={409: {"description": "TELEOP mode is required"}},
)
def start_teleop(
    teleop_service: TeleopService = Depends(get_teleop_service),
    control_mode_service: ControlModeService = Depends(get_control_mode_service),
) -> TeleopResponse:
    """Start teleoperation mode.

    Transitions the system from IDLE to READY state, allowing the operator to control the robot.

    Args:
        teleop_service: Injected TeleopService dependency.
        control_mode_service: Runtime mode guard.

    Returns:
        TeleopResponse: Result of the start teleoperation operation.

    Raises:
        HTTPException: If the operation fails.
    """
    logger.info("[POST] /api/v1/teleop/start | Start teleop requested")

    # Implicit mode switch: acquiring the arm for teleop first selects the VR
    # source on the mux (safely tearing down any active inference). set_mode
    # rolls itself back to idle on its own failure, so it needs no extra cleanup.
    try:
        control_mode_service.set_mode(ControlMode.TELEOP)
    except ControlModeConflict as e:
        raise HTTPException(status_code=409, detail=str(e)) from e
    except Exception as e:
        logger.error(f"Failed to select teleop control mode: {e}")
        raise HTTPException(status_code=500, detail=f"Failed to start teleoperation: {e}") from e

    # The mux is now armed for teleop. If node startup fails, the mux would be
    # left armed with the stack down, so fail closed by returning it to idle.
    try:
        return control_mode_service.run_guarded(
            ControlMode.TELEOP, "Start teleoperation", teleop_service.start_teleop
        )
    except Exception as e:
        with contextlib.suppress(Exception):
            control_mode_service.set_mode(ControlMode.IDLE)
        if isinstance(e, ControlModeConflict):
            raise HTTPException(status_code=409, detail=str(e)) from e
        logger.error(f"Failed to start teleoperation: {e}")
        raise HTTPException(status_code=500, detail=f"Failed to start teleoperation: {e}") from e


@router.post("/api/v1/teleop/stop", response_model=TeleopResponse)
def stop_teleop(
    control_mode_service: ControlModeService = Depends(get_control_mode_service),
) -> TeleopResponse:
    """Stop teleoperation mode.

    Returns the mux to IDLE, which tears down the teleop ROS nodes and
    transitions the system back to IDLE state (fail-closed: hardware ownership
    is revoked before teardown).

    Args:
        control_mode_service: Runtime mode guard that owns the safe teardown.

    Returns:
        TeleopResponse: Result of the stop teleoperation operation.

    Raises:
        HTTPException: If the operation fails.
    """
    logger.info("[POST] /api/v1/teleop/stop | Stop teleop requested")
    try:
        control_mode_service.set_mode(ControlMode.IDLE)
        return TeleopResponse(status="success", message="Teleoperation stopped")
    except ControlModeConflict as e:
        raise HTTPException(status_code=409, detail=str(e)) from e
    except Exception as e:
        logger.error(f"Failed to stop teleoperation: {e}")
        raise HTTPException(status_code=500, detail=f"Failed to stop teleoperation: {e}") from e


@router.post(
    "/api/v1/teleop/start_syncing",
    response_model=TeleopResponse,
    responses={409: {"description": "TELEOP mode is required"}},
)
def start_syncing(
    teleop_service: TeleopService = Depends(get_teleop_service),
    control_mode_service: ControlModeService = Depends(get_control_mode_service),
) -> TeleopResponse:
    """Start syncing.

    Transitions the system from READY to SYNCING state.

    Args:
        teleop_service: Injected TeleopService dependency.
        control_mode_service: Runtime mode guard.

    Returns:
        TeleopResponse: Result of the start syncing operation.

    Raises:
        HTTPException: If the operation fails.
    """
    logger.info("[POST] /api/v1/teleop/start_syncing | Start syncing requested")
    try:
        return control_mode_service.run_guarded(
            ControlMode.TELEOP, "Sync teleoperation", teleop_service.start_syncing
        )
    except ControlModeConflict as e:
        raise HTTPException(status_code=409, detail=str(e)) from e
    except Exception as e:
        logger.error(f"Failed to engage arm: {e}")
        raise HTTPException(status_code=500, detail=f"Failed to engage arm: {e}") from e


@router.get("/api/v1/teleop/status", response_model=TeleopStatusResponse)
def teleop_status(
    teleop_service: TeleopService = Depends(get_teleop_service),
) -> TeleopStatusResponse:
    """Get the current status of teleoperation.

    Args:
        teleop_service: Injected TeleopService dependency.

    Returns:
        TeleopStatusResponse: Indicates if teleoperation is active or not.
    """
    logger.info("[GET] /api/v1/teleop/status | Teleop status requested")
    try:
        return teleop_service.get_teleop_status()
    except Exception as e:
        logger.error(f"Failed to get teleoperation status: {e}")
        raise HTTPException(status_code=500, detail=f"Failed to get teleoperation status: {e}") from e
