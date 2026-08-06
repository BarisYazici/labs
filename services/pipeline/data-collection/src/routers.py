"""Router registration for the data-collection app.

Extracted from ``main`` so the registry-gated mounting is unit-testable: importing
``main`` would execute its module-scope config loading, which no test can satisfy.
"""

from fastapi import FastAPI

from handlers import (
    camera,
    control_mode,
    devices,
    episode,
    health,
    inference,
    platform,
    recording,
    robot,
    system,
    tasks,
    teleop,
    vr_ui_events,
)


def include_routers(app: FastAPI, *, inference_enabled: bool) -> None:
    """Mount every router this deployment declares.

    Args:
        app: The FastAPI application to mount onto.
        inference_enabled: ``PlatformRegistry.inference_enabled``, i.e.
            ``embodiment.platform.inference`` (default True). When False the
            inference router is not mounted at all, so ``/api/v1/inference/*``
            404s and no ``InferenceService`` is ever constructed — the UI nav
            gating in Task 12 is cosmetic; this is the real gate.
    """
    app.include_router(health.router, tags=["Health"])
    app.include_router(teleop.router, tags=["Teleoperation"])
    app.include_router(control_mode.router, tags=["Control Mode"])
    app.include_router(platform.router, tags=["Platform"])
    if inference_enabled:
        app.include_router(inference.router, tags=["Inference"])
    app.include_router(robot.router, tags=["Robot"])
    app.include_router(episode.router, tags=["Episode"])
    app.include_router(recording.router, tags=["Recording"])
    app.include_router(devices.router, tags=["Devices"])
    app.include_router(camera.router, tags=["Camera"])
    app.include_router(system.router, tags=["System"])
    app.include_router(tasks.router, tags=["Tasks"])
    app.include_router(vr_ui_events.router, tags=["VR UI"])
