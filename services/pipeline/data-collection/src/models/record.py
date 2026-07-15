"""Models for record endpoints."""

from pydantic import BaseModel


class RecordResponse(BaseModel):
    """Response model for record endpoints."""

    status: str
    message: str
