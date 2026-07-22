"""Models for runtime robot control-source selection."""

from enum import StrEnum

from pydantic import BaseModel


class ControlMode(StrEnum):
    """Operator-facing control modes."""

    IDLE = "IDLE"
    TELEOP = "TELEOP"
    INFERENCE = "INFERENCE"


class ControlModeRequest(BaseModel):
    """Request to select a control mode."""

    mode: ControlMode


class ControlModeResponse(BaseModel):
    """Authoritative control mode reported by the source mux."""

    mode: ControlMode
    mux_source: str
    available: bool = True
    message: str | None = None
