from __future__ import annotations

from pydantic import BaseModel

from models.control_mode import ControlMode


class ActiveEpisode(BaseModel):
    """Represents an active episode summary."""

    id: str
    status: str
    started_on: str | None = None
    task_id: str | None = None


class SystemGetResponse(BaseModel):
    """Detailed system information model."""

    workflow_state: str
    recording_state: str
    control_mode: ControlMode
    control_mode_available: bool
    control_mode_message: str | None = None
    system_status: str
    station_id: str
    active_episode: ActiveEpisode | None = None
    episode_count: int = 0
