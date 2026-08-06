"""Platform bring-up endpoints: aggregate state plus per-unit actions."""

from fastapi import APIRouter, Depends

from dependencies import get_platform_service_or_503
from models.platform import PlatformStatus
from services.platform import PlatformService

router: APIRouter = APIRouter()


@router.get("/api/v1/platform", response_model=PlatformStatus)
def get_platform(service: PlatformService = Depends(get_platform_service_or_503)) -> PlatformStatus:
    """Return live state for every declared unit.

    Never fails because one unit is unreachable: that unit reports its own error.
    A 503 here means the ROS node itself isn't connected, so no per-unit clients
    exist yet at all (see ``get_platform_service_or_503``).
    """
    return service.status()
