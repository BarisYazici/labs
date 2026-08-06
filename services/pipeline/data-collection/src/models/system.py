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
    #: Why the workflow last stopped on its own (a controller coordinator dropping takes
    #: the whole workflow down with it). ``None`` when it did not, or once the operator
    #: has engaged again. See ``FrankaWorkflowStateMachine.last_stop_reason``.
    workflow_stop_reason: str | None = None
    system_status: str
    station_id: str
    active_episode: ActiveEpisode | None = None
    episode_count: int = 0
