"""Models for inference control endpoints."""

from __future__ import annotations

from typing import Literal

from pydantic import BaseModel


class InferenceTarget(BaseModel):
    """A single inference-server target the policy node can connect to.

    Represents the multi-infrastructure abstraction: a ``remote`` target points
    at a GPU inference server (e.g. ``ws://policy.example.com:8765``) while a
    ``local`` target (e.g. ``fake``) runs without a real server.
    """

    name: str
    endpoint: str
    type: Literal["remote", "local"]
    #: Best-effort reachability, populated only on config responses (never set
    #: in YAML config): True for local targets, cached TCP-probe result for
    #: remote targets, None when not populated.
    reachable: bool | None = None


class InferenceConfigResponse(BaseModel):
    """Response model for the inference config endpoint."""

    default_target: str
    targets: list[InferenceTarget]


class InferenceResponse(BaseModel):
    """Response model for inference start/stop/set-task endpoints."""

    status: str
    message: str


class InferenceStatusResponse(BaseModel):
    """Response model for the inference status endpoint."""

    is_active: bool
    current_target: str | None = None
    current_task: str | None = None
    server_reachable: bool
    last_message: str | None = None
