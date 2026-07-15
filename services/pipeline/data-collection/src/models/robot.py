"""Response models for robot-control (recover / gravity-compensation) endpoints."""

from pydantic import BaseModel


class RobotActionResponse(BaseModel):
    """Result of a robot-control action (recover / gravity-comp).

    ``status`` is ``"success"`` when every step worked, ``"partial"`` when some
    steps failed (e.g. a Desk-side user-stop or dropped FCI the backend can't
    clear), and ``"error"`` on an unexpected failure. ``detail`` carries the
    per-step booleans for debugging in the UI.
    """

    status: str
    message: str
    detail: dict | None = None
