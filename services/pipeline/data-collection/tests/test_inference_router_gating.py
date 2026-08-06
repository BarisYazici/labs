from unittest.mock import MagicMock

from fastapi import FastAPI
from fastapi.testclient import TestClient

import dependencies
from handlers import control_mode as control_mode_handler
from routers import include_routers

# Sibling test module, imported by bare name (pytest puts tests/ on sys.path).
from test_platform_service import make_registry

MOBILE = make_registry()                                      # inference_enabled False
DROID = make_registry(arms=("fr3",), spine=False, base=False, inference=True)


def _paths(app: FastAPI) -> set[str]:
    return {route.path for route in app.routes if hasattr(route, "path")}


def test_inference_routes_are_absent_when_the_registry_disables_inference():
    app = FastAPI()
    include_routers(app, inference_enabled=MOBILE.inference_enabled)
    assert [path for path in _paths(app) if path.startswith("/api/v1/inference")] == []
    assert "/api/v1/platform" in _paths(app)  # everything else is still mounted
    assert TestClient(app).get("/api/v1/inference/status").status_code == 404


def test_inference_routes_are_mounted_for_fr3_droid():
    app = FastAPI()
    include_routers(app, inference_enabled=DROID.inference_enabled)
    assert [path for path in _paths(app) if path.startswith("/api/v1/inference")]


def test_control_mode_route_resolves_real_dependency_chain_without_constructing_inference_service(
    monkeypatch,
) -> None:
    """I3: the inference gate must hold end-to-end, not just at router mounting.

    Before this fix, ``get_control_mode_service`` depended on
    ``get_inference_service`` unconditionally, so simply hitting
    ``GET /api/v1/control-mode`` on a mobile-style (inference-disabled) registry
    constructed a real ``InferenceService`` even though the inference router was
    never mounted. This exercises the *real* dependency chain end to end — only
    the leaf collaborators unrelated to inference gating (robot service, mux,
    teleop, recording state machine) are mocked; ``get_platform_registry`` and
    ``get_inference_service_if_enabled`` run for real — and asserts no
    ``InferenceService`` singleton was ever built.
    """
    monkeypatch.setattr(dependencies, "_inference_service_instance", None, raising=False)
    monkeypatch.setattr(dependencies, "_control_mode_service_instance", None, raising=False)
    monkeypatch.setattr(dependencies, "get_platform_registry", lambda: MOBILE)

    mux = MagicMock()
    mux.get_active_source.return_value = "idle"

    app = FastAPI()
    app.include_router(control_mode_handler.router)
    app.dependency_overrides[dependencies.get_robot_service] = lambda: MagicMock()
    app.dependency_overrides[dependencies.get_control_mux] = lambda: mux
    app.dependency_overrides[dependencies.get_teleop_service] = lambda: MagicMock()
    app.dependency_overrides[dependencies.get_recording_state_machine] = lambda: MagicMock()

    try:
        response = TestClient(app).get("/api/v1/control-mode")

        assert response.status_code == 200
        assert response.json()["mode"] == "IDLE"
        assert dependencies._inference_service_instance is None
    finally:
        # The real get_control_mode_service constructs a live ControlModeService
        # (with a background status-refresh daemon thread) as a process-wide
        # singleton; stop it so it doesn't keep polling the mock mux for the rest
        # of the test session (same cleanup test_control_mode_service.py uses).
        if dependencies._control_mode_service_instance is not None:
            dependencies._control_mode_service_instance.shutdown()
