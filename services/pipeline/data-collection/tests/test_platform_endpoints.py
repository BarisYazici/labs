from fastapi.testclient import TestClient

from fastapi import FastAPI

from dependencies import get_platform_service
from handlers import platform as platform_handler
from services.platform import PlatformService

# pytest inserts the tests/ directory itself on sys.path (no __init__.py there),
# so sibling test modules are imported by bare name, not as `tests.<module>`.
from test_platform_service import FakeArm, FakeBase, FakeSpine, make_registry


def build_app(service: PlatformService) -> TestClient:
    app = FastAPI()
    app.include_router(platform_handler.router)
    app.dependency_overrides[get_platform_service] = lambda: service
    return TestClient(app)


def test_get_platform_returns_every_unit():
    registry = make_registry()
    service = PlatformService(
        registry=registry,
        arm_clients={"left": FakeArm(state="FOLLOWING", source="vr"), "right": FakeArm()},
        spine_client=FakeSpine(),
        base_client=FakeBase(),
    )
    response = build_app(service).get("/api/v1/platform")
    assert response.status_code == 200
    body = response.json()
    assert list(body["arms"]) == ["left", "right"]
    assert body["arms"]["left"]["coordinator_state"] == "FOLLOWING"
    assert body["spine"]["ros_reachable"] is True
    assert body["base"]["alive"] is True
    assert body["inference_enabled"] is False


def test_get_platform_is_200_even_when_a_unit_is_down():
    registry = make_registry()
    service = PlatformService(
        registry=registry,
        arm_clients={"left": FakeArm(raises="state"), "right": FakeArm()},
        spine_client=FakeSpine(raises="get_state"),
        base_client=FakeBase(raises=True),
    )
    response = build_app(service).get("/api/v1/platform")
    assert response.status_code == 200
    body = response.json()
    assert body["arms"]["left"]["error"]
    assert body["spine"]["ros_reachable"] is False
    assert body["base"]["alive"] is False
