"""Robot-control actions must name the arm they target, never assume one."""

import inspect
from unittest.mock import MagicMock

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from dependencies import get_platform_registry, get_robot_service
from handlers import robot as robot_handler
from handlers.robot import resolve_arm_namespace
from services.franka_robot import FrankaRobotService
from services.platform_registry import UnknownUnitError

# Sibling test module, imported by bare name (pytest puts tests/ on sys.path).
from test_platform_service import make_registry


@pytest.mark.parametrize(
    "method",
    [
        "trigger_policy_inference",
        "is_policy_service_ready",
        "set_policy_params",
        "recover_robot",
        "engage_gravity_comp",
    ],
)
def test_namespace_has_no_default(method):
    signature = inspect.signature(getattr(FrankaRobotService, method))
    assert signature.parameters["namespace"].default is inspect.Parameter.empty


def test_single_arm_deployment_resolves_the_only_arm():
    registry = make_registry(arms=("fr3",), spine=False, base=False, inference=True)
    assert resolve_arm_namespace(registry, None).name == "fr3"


def test_multi_arm_deployment_requires_an_explicit_arm():
    registry = make_registry()
    with pytest.raises(UnknownUnitError, match="left, right"):
        resolve_arm_namespace(registry, None)


def test_explicit_arm_is_validated_against_the_registry():
    registry = make_registry()
    assert resolve_arm_namespace(registry, "right").name == "right"
    with pytest.raises(UnknownUnitError):
        resolve_arm_namespace(registry, "middle")


def _recovery_app(registry, robot_service):
    """A FastAPI app exposing the two robot-control endpoints against fakes."""
    app = FastAPI()
    app.include_router(robot_handler.router)
    app.dependency_overrides[get_platform_registry] = lambda: registry
    app.dependency_overrides[get_robot_service] = lambda: robot_service
    return app


@pytest.mark.parametrize(
    ("path", "method"),
    [("/api/v1/robot/recover", "recover_robot"), ("/api/v1/robot/gravity-comp", "engage_gravity_comp")],
)
def test_recovery_endpoints_pass_the_arms_controller_layout_to_the_robot_service(path, method):
    """The mobile rig's ONE root controller_manager and prefixed broadcaster must reach
    FrankaRobotService — deriving them from the namespace targets nonexistent ROS names."""
    registry = make_registry(
        arms=("left", "right"),
        controller_manager_namespace="/controller_manager",
        robot_state_broadcaster="{arm}_franka_robot_state_broadcaster",
    )
    robot_service = MagicMock()
    getattr(robot_service, method).return_value = {"gravity_comp": True, "hardware_active": True}

    response = TestClient(_recovery_app(registry, robot_service)).post(f"{path}?arm=left")

    assert response.status_code == 200
    call = getattr(robot_service, method).call_args
    assert call.args == ("left",)
    assert call.kwargs == {
        "controller_manager_namespace": "/controller_manager",
        "robot_state_broadcaster": "left_franka_robot_state_broadcaster",
    }


@pytest.mark.parametrize(
    ("path", "method"),
    [("/api/v1/robot/recover", "recover_robot"), ("/api/v1/robot/gravity-comp", "engage_gravity_comp")],
)
def test_recovery_endpoints_keep_the_stock_layout_for_a_single_arm_rig(path, method):
    """fr3_droid: parameterless request, stock per-arm CM and unprefixed broadcaster."""
    registry = make_registry(arms=("fr3",), spine=False, base=False, inference=True)
    robot_service = MagicMock()
    getattr(robot_service, method).return_value = {"gravity_comp": True, "hardware_active": True}

    response = TestClient(_recovery_app(registry, robot_service)).post(path)

    assert response.status_code == 200
    call = getattr(robot_service, method).call_args
    assert call.args == ("fr3",)
    assert call.kwargs == {
        "controller_manager_namespace": "/fr3/controller_manager",
        "robot_state_broadcaster": "franka_robot_state_broadcaster",
    }
