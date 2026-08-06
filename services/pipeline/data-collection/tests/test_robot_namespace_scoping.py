"""Robot-control actions must name the arm they target, never assume one."""

import inspect

import pytest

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
    assert resolve_arm_namespace(registry, None) == "fr3"


def test_multi_arm_deployment_requires_an_explicit_arm():
    registry = make_registry()
    with pytest.raises(UnknownUnitError, match="left, right"):
        resolve_arm_namespace(registry, None)


def test_explicit_arm_is_validated_against_the_registry():
    registry = make_registry()
    assert resolve_arm_namespace(registry, "right") == "right"
    with pytest.raises(UnknownUnitError):
        resolve_arm_namespace(registry, "middle")
