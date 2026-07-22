"""Models for VR UI navigation events."""

from typing import Literal

from pydantic import BaseModel

UiEventName = Literal["left", "right", "up", "down", "activate"]


class UiEvent(BaseModel):
    """A sequenced VR UI navigation event."""

    sequence: int
    event: UiEventName


class UiEventResponse(BaseModel):
    """Response containing UI events newer than a requested sequence."""

    events: list[UiEvent]
