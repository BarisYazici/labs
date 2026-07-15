"""Robot-control endpoints: recover the FR3 after a reflex, and put it in
gravity-compensation (compliant / hand-guidable) mode.

These are decoupled from inference on purpose: a reflex (joint_velocity_violation)
deactivates the hardware and drops all controllers, and the operator needs to
recover + hand-guide the arm independently of whether a policy is loaded.
"""

from fastapi import APIRouter, Depends, HTTPException
from loguru import logger

from dependencies import get_robot_service
from models.robot import RobotActionResponse
from services.franka_robot import FrankaRobotService

router: APIRouter = APIRouter()


@router.post("/api/v1/robot/recover", response_model=RobotActionResponse)
def recover_robot(
    robot_service: FrankaRobotService = Depends(get_robot_service),
) -> RobotActionResponse:
    """Recover the FR3 after a reflex / hardware deactivation.

    Re-activates the hardware component (clears the latched reflex via libfranka
    automaticErrorRecovery on reconnect) and the state broadcasters. Cannot clear
    a Desk user-stop or a dropped FCI connection — those return ``partial``.
    """
    logger.info("[POST] /api/v1/robot/recover")
    try:
        res = robot_service.recover_robot()
        ok = all(res.values())
        return RobotActionResponse(
            status="success" if ok else "partial",
            message=(
                "Robot recovered — state flowing again."
                if ok
                else "Partial recovery. If it persists, re-enable the robot in Franka Desk "
                "(user-stop) or restart franka-robot (dropped FCI)."
            ),
            detail=res,
        )
    except Exception as e:
        logger.error(f"Robot recover failed: {e}")
        raise HTTPException(status_code=500, detail=f"Robot recover failed: {e}") from e


@router.post("/api/v1/robot/gravity-comp", response_model=RobotActionResponse)
def gravity_comp(
    robot_service: FrankaRobotService = Depends(get_robot_service),
) -> RobotActionResponse:
    """Recover the arm, then put it in gravity-compensation (compliant) mode.

    The arm becomes hand-guidable. Recovers first so the controller can start
    even right after a reflex.
    """
    logger.info("[POST] /api/v1/robot/gravity-comp")
    try:
        res = robot_service.engage_gravity_comp()
        ok = bool(res.get("gravity_comp"))
        return RobotActionResponse(
            status="success" if ok else "partial",
            message=(
                "Gravity compensation active — arm is compliant / hand-guidable."
                if ok
                else "Could not enter gravity compensation. Check the robot is enabled in "
                "Franka Desk (user-stop / FCI) — the backend recovered what it could."
            ),
            detail=res,
        )
    except Exception as e:
        logger.error(f"Gravity-comp failed: {e}")
        raise HTTPException(status_code=500, detail=f"Gravity-comp failed: {e}") from e
