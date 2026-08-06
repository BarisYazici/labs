from pydantic import BaseModel


class StepResult(BaseModel):
    """One step of a multi-step unit action, such as an engage or fault-reset sequence."""

    step: str
    ok: bool
    detail: str | None = None


class ArmStatus(BaseModel):
    """Live state of a single arm unit, as read from its ROS surfaces.

    A field keeps its default (``"UNKNOWN"``/``"unknown"``/``None``) when the surface
    that would populate it could not be reached; ``error`` then explains why.
    """

    name: str
    coordinator_state: str = "UNKNOWN"
    mux_source: str = "unknown"
    mux_status: str | None = None
    error: str | None = None


class SpineStatus(BaseModel):
    """Live state of the lift spine, as read from its ROS surfaces.

    ``ros_reachable`` distinguishes "the ROS services timed out" (``False``, spine
    may still be reachable over its REST API) from "ROS answered and the spine is
    faulted" (``True`` with ``error_code``/``error_description`` set).
    """

    state: str = "UNKNOWN"
    position_mm: float | None = None
    error_code: str | None = None
    error_description: str | None = None
    ros_reachable: bool = False
    error: str | None = None


class BaseStatus(BaseModel):
    """Live state of the mobile base's drive controller.

    ``alive`` is derived from how recently the controller published a twist or
    odometry message, not from a direct health check.
    """

    alive: bool = False
    last_twist_age_s: float | None = None
    last_odom_age_s: float | None = None
    error: str | None = None


class PlatformStatus(BaseModel):
    """Live state of every unit this deployment declares.

    A unit that cannot be read reports its own ``error`` string; the response as a
    whole never fails because one unit is unreachable.
    """

    arms: dict[str, ArmStatus]
    spine: SpineStatus | None = None
    base: BaseStatus | None = None
    inference_enabled: bool = True


class UnitActionResponse(BaseModel):
    """Result of a multi-step action (engage, fault-reset, ...) performed on one unit."""

    status: str
    unit: str
    message: str
    steps: list[StepResult] = []
