"""Robot-control endpoints: recover an arm after a reflex, and put it in
gravity-compensation (compliant / hand-guidable) mode.

These are decoupled from inference on purpose: a reflex (joint_velocity_violation)
deactivates the hardware and drops all controllers, and the operator needs to
recover + hand-guide the arm independently of whether a policy is loaded.

Both actions target exactly one arm. On a single-arm rig the ``arm`` parameter is
optional and resolves to the only declared arm; on a multi-arm rig it is mandatory,
because recovering an unnamed "the robot" would silently address the wrong one.
"""

from fastapi import APIRouter, Depends, HTTPException, Query
from loguru import logger

from dependencies import get_platform_registry, get_robot_service
from models.robot import RobotActionResponse
from services.franka_robot import FrankaRobotService
from services.platform_registry import ArmUnit, PlatformRegistry, UnknownUnitError

router: APIRouter = APIRouter()


def resolve_arm_namespace(registry: PlatformRegistry, arm: str | None) -> ArmUnit:
    """Resolve the arm a robot-control action targets.

    Returns the whole ``ArmUnit``, not just its name: recovery has to address the arm's
    controller_manager and its franka_robot_state_broadcaster, and those two names are
    rig *layout* — not a convention derivable from the namespace (see ``ArmUnit``).

    With exactly one declared arm the parameter is optional (fr3_droid keeps its
    parameterless buttons). With more than one, it is mandatory.

    Raises:
        UnknownUnitError: If ``arm`` is undeclared, or omitted on a multi-arm rig.
    """
    if arm is not None:
        return registry.arm(arm)
    if len(registry.arms) == 1:
        return registry.arms[0]
    raise UnknownUnitError(
        f"This deployment declares more than one arm; pass ?arm=<name>. Declared arms: {', '.join(registry.arm_names)}"
    )


@router.post("/api/v1/robot/recover", response_model=RobotActionResponse)
def recover_robot(
    arm: str | None = Query(default=None),
    robot_service: FrankaRobotService = Depends(get_robot_service),
    registry: PlatformRegistry = Depends(get_platform_registry),
) -> RobotActionResponse:
    """Recover one arm after a reflex / hardware deactivation.

    Re-activates the hardware component (clears the latched reflex via libfranka
    automaticErrorRecovery on reconnect) and the state broadcasters. Cannot clear
    a Desk user-stop or a dropped FCI connection — those return ``partial``.

    ``?arm=`` names the arm to recover; it is optional on a single-arm deployment
    and mandatory once more than one arm is declared.
    """
    logger.info(f"[POST] /api/v1/robot/recover arm={arm!r}")
    try:
        unit = resolve_arm_namespace(registry, arm)
    except UnknownUnitError as e:
        raise HTTPException(status_code=404, detail=str(e)) from e
    namespace = unit.name
    try:
        res = robot_service.recover_robot(
            namespace,
            controller_manager_namespace=unit.controller_manager_namespace,
            robot_state_broadcaster=unit.robot_state_broadcaster,
        )
        ok = all(res.values())
        return RobotActionResponse(
            status="success" if ok else "partial",
            message=(
                f"Robot {namespace!r} recovered — state flowing again."
                if ok
                else f"Partial recovery of {namespace!r}. If it persists, re-enable the robot "
                "in Franka Desk (user-stop) or restart franka-robot (dropped FCI)."
            ),
            detail=res,
        )
    except Exception as e:
        logger.error(f"Robot recover failed for {namespace!r}: {e}")
        raise HTTPException(status_code=500, detail=f"Robot recover failed: {e}") from e


@router.post("/api/v1/robot/gravity-comp", response_model=RobotActionResponse)
def gravity_comp(
    arm: str | None = Query(default=None),
    robot_service: FrankaRobotService = Depends(get_robot_service),
    registry: PlatformRegistry = Depends(get_platform_registry),
) -> RobotActionResponse:
    """Recover one arm, then put it in gravity-compensation (compliant) mode.

    The arm becomes hand-guidable. Recovers first so the controller can start
    even right after a reflex.

    ``?arm=`` names the arm to make compliant; it is optional on a single-arm
    deployment and mandatory once more than one arm is declared.
    """
    logger.info(f"[POST] /api/v1/robot/gravity-comp arm={arm!r}")
    try:
        unit = resolve_arm_namespace(registry, arm)
    except UnknownUnitError as e:
        raise HTTPException(status_code=404, detail=str(e)) from e
    namespace = unit.name
    try:
        res = robot_service.engage_gravity_comp(
            namespace,
            controller_manager_namespace=unit.controller_manager_namespace,
            robot_state_broadcaster=unit.robot_state_broadcaster,
        )
        ok = bool(res.get("gravity_comp"))
        return RobotActionResponse(
            status="success" if ok else "partial",
            message=(
                f"Gravity compensation active on {namespace!r} — arm is compliant / hand-guidable."
                if ok
                else f"Could not enter gravity compensation on {namespace!r}. Check the robot is "
                "enabled in Franka Desk (user-stop / FCI) — the backend recovered what it could."
            ),
            detail=res,
        )
    except Exception as e:
        logger.error(f"Gravity-comp failed for {namespace!r}: {e}")
        raise HTTPException(status_code=500, detail=f"Gravity-comp failed: {e}") from e
