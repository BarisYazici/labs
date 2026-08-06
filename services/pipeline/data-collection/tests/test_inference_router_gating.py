from fastapi import FastAPI
from fastapi.testclient import TestClient

import dependencies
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


def test_no_inference_service_is_constructed_when_inference_is_disabled(monkeypatch):
    monkeypatch.setattr(dependencies, "_inference_service_instance", None, raising=False)
    app = FastAPI()
    include_routers(app, inference_enabled=MOBILE.inference_enabled)
    TestClient(app).get("/api/v1/inference/status")
    assert dependencies._inference_service_instance is None
