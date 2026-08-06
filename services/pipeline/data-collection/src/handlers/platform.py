"""Platform bring-up endpoints: aggregate state plus per-unit actions."""

from fastapi import APIRouter, Depends, HTTPException
from loguru import logger

from dependencies import get_platform_service_or_503
from models.platform import PlatformStatus, UnitActionResponse
from services.platform import PlatformService
from services.platform_registry import UnknownUnitError

router: APIRouter = APIRouter()


@router.get("/api/v1/platform", response_model=PlatformStatus)
def get_platform(service: PlatformService = Depends(get_platform_service_or_503)) -> PlatformStatus:
    """Return live state for every declared unit.

    Never fails because one unit is unreachable: that unit reports its own error.
    A 503 here means the ROS node itself isn't connected, so no per-unit clients
    exist yet at all (see ``get_platform_service_or_503``).
    """
    return service.status()


@router.post(
    "/api/v1/arms/{name}/engage",
    response_model=UnitActionResponse,
    responses={404: {"description": "Unknown arm"}},
)
def engage_arm(
    name: str, service: PlatformService = Depends(get_platform_service_or_503)
) -> UnitActionResponse:
    """Drive one arm to FOLLOWING and select the VR source (idempotent)."""
    logger.info(f"[POST] /api/v1/arms/{name}/engage")
    try:
        return service.engage_arm(name)
    except UnknownUnitError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc


@router.post(
    "/api/v1/arms/{name}/stop",
    response_model=UnitActionResponse,
    responses={404: {"description": "Unknown arm"}},
)
def stop_arm(
    name: str, service: PlatformService = Depends(get_platform_service_or_503)
) -> UnitActionResponse:
    """Call the coordinator's stop service for one arm."""
    logger.info(f"[POST] /api/v1/arms/{name}/stop")
    try:
        return service.stop_arm(name)
    except UnknownUnitError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc


@router.post(
    "/api/v1/arms/{name}/fault-reset",
    response_model=UnitActionResponse,
    responses={404: {"description": "Unknown arm"}},
)
def fault_reset_arm(
    name: str, service: PlatformService = Depends(get_platform_service_or_503)
) -> UnitActionResponse:
    """Stop, then re-run the engage sequence for one arm, clearing a latched FAULT_HOLD."""
    logger.info(f"[POST] /api/v1/arms/{name}/fault-reset")
    try:
        return service.fault_reset_arm(name)
    except UnknownUnitError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
