from unittest.mock import MagicMock

from fastapi.testclient import TestClient

from fastapi import FastAPI

import dependencies
from dependencies import get_platform_service_or_503
from handlers import platform as platform_handler
from services.platform import PlatformService

# pytest inserts the tests/ directory itself on sys.path (no __init__.py there),
# so sibling test modules are imported by bare name, not as `tests.<module>`.
from test_platform_service import FakeArm, FakeBase, FakeSpine, make_registry


def build_app(service: PlatformService) -> TestClient:
    app = FastAPI()
    app.include_router(platform_handler.router)
    # The route depends on get_platform_service_or_503 (a thin 503-translating
    # wrapper around get_platform_service, see the I4 fix report) — override that,
    # not the raising get_platform_service it wraps.
    app.dependency_overrides[get_platform_service_or_503] = lambda: service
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


def test_get_platform_is_503_not_an_unhandled_500_when_the_ros_node_is_unavailable(monkeypatch):
    """I4 regression: a degraded ROS start must not 500 the platform route.

    build_platform_service raises RuntimeError when robot_service.node is None
    (deliberately tolerated by BaseRobotService._initialize_ros2). That raise
    happens inside get_platform_service, which get_platform_service_or_503 (the
    route's real dependency, left un-overridden here) must translate into a
    clean 503 rather than letting it escape as an unhandled exception.
    """
    monkeypatch.setattr(dependencies, "_platform_service_instance", None, raising=False)
    monkeypatch.setattr(dependencies, "get_platform_registry", make_registry)
    robot_service = MagicMock()
    robot_service.node = None

    app = FastAPI()
    app.include_router(platform_handler.router)
    app.dependency_overrides[dependencies.get_robot_service] = lambda: robot_service

    response = TestClient(app).get("/api/v1/platform")

    assert response.status_code == 503
    assert "unavailable" in response.json()["detail"].lower()


def test_engage_endpoint_returns_the_step_list():
    registry = make_registry()
    service = PlatformService(
        registry=registry,
        arm_clients={"left": FakeArm(), "right": FakeArm()},
        spine_client=FakeSpine(),
        base_client=FakeBase(),
    )
    response = build_app(service).post("/api/v1/arms/left/engage")
    assert response.status_code == 200
    assert response.json()["status"] == "success"
    assert response.json()["steps"][-1]["step"] == "select_vr"


def test_engage_endpoint_404s_on_an_undeclared_arm():
    registry = make_registry()
    service = PlatformService(
        registry=registry,
        arm_clients={"left": FakeArm(), "right": FakeArm()},
        spine_client=FakeSpine(),
        base_client=FakeBase(),
    )
    response = build_app(service).post("/api/v1/arms/middle/engage")
    assert response.status_code == 404
    assert "middle" in response.json()["detail"]


def test_spine_endpoint_404s_when_the_deployment_declares_no_spine():
    registry = make_registry(arms=("fr3",), spine=False, base=False, inference=True)
    service = PlatformService(
        registry=registry, arm_clients={"fr3": FakeArm()}, spine_client=None, base_client=None
    )
    response = build_app(service).post("/api/v1/spine/switch-on")
    assert response.status_code == 404
    assert "spine" in response.json()["detail"].lower()


def test_spine_fault_reset_endpoint_404s_when_the_deployment_declares_no_spine():
    registry = make_registry(arms=("fr3",), spine=False, base=False, inference=True)
    service = PlatformService(
        registry=registry, arm_clients={"fr3": FakeArm()}, spine_client=None, base_client=None
    )
    response = build_app(service).post("/api/v1/spine/fault-reset")
    assert response.status_code == 404
    assert "spine" in response.json()["detail"].lower()
