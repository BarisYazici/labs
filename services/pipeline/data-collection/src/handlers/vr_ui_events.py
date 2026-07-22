"""HTTP endpoint for queued VR UI navigation events."""

from typing import Annotated

from fastapi import APIRouter, Depends, Query

from dependencies import get_ui_event_service
from models.vr_ui_event import UiEventResponse
from services.vr_ui_events import UiEventService

router = APIRouter()


@router.get("/api/v1/vr/ui-events", response_model=UiEventResponse)
def get_ui_events(
    after: Annotated[int, Query(ge=0)],
    wait_s: Annotated[float, Query(ge=0.0, le=30.0)] = 15.0,
    event_service: UiEventService = Depends(get_ui_event_service),
) -> UiEventResponse:
    """Return newer UI events, waiting briefly when the backlog is empty."""
    return UiEventResponse(events=event_service.wait_for_events(after, wait_s))
