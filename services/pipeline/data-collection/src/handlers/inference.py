"""Inference control endpoints handler.

This module provides endpoints to start/stop policy inference on the
franka_policy ROS2 node and to select an inference-server target.
"""

from fastapi import APIRouter, Depends, HTTPException, Query
from loguru import logger

from dependencies import get_inference_service
from models.inference import InferenceConfigResponse, InferenceResponse, InferenceStatusResponse
from services.inference import InferenceService

router: APIRouter = APIRouter()


@router.get("/api/v1/inference/config", response_model=InferenceConfigResponse)
def inference_config(
    inference_service: InferenceService = Depends(get_inference_service),
) -> InferenceConfigResponse:
    """Get the inference target registry (default target and available targets)."""
    logger.info("[GET] /api/v1/inference/config | Inference config requested")
    try:
        return inference_service.get_config()
    except Exception as e:
        logger.error(f"Failed to get inference config: {e}")
        raise HTTPException(status_code=500, detail=f"Failed to get inference config: {e}") from e


@router.get("/api/v1/inference/status", response_model=InferenceStatusResponse)
def inference_status(
    inference_service: InferenceService = Depends(get_inference_service),
) -> InferenceStatusResponse:
    """Get the current inference status and target reachability."""
    logger.info("[GET] /api/v1/inference/status | Inference status requested")
    try:
        return inference_service.status()
    except Exception as e:
        logger.error(f"Failed to get inference status: {e}")
        raise HTTPException(status_code=500, detail=f"Failed to get inference status: {e}") from e


@router.post("/api/v1/inference/start", response_model=InferenceResponse)
def start_inference(
    target: str = Query(..., description="Name of a registered inference target."),
    task: str = Query(..., description="Language instruction / task to run."),
    inference_service: InferenceService = Depends(get_inference_service),
) -> InferenceResponse:
    """Start policy inference against ``target`` with the given ``task``."""
    logger.info(f"[POST] /api/v1/inference/start | target={target!r} task={task!r}")
    try:
        return inference_service.start_inference(target=target, task=task)
    except Exception as e:
        logger.error(f"Failed to start inference: {e}")
        raise HTTPException(status_code=500, detail=f"Failed to start inference: {e}") from e


@router.post("/api/v1/inference/stop", response_model=InferenceResponse)
def stop_inference(
    inference_service: InferenceService = Depends(get_inference_service),
) -> InferenceResponse:
    """Stop policy inference and mark the node inactive."""
    logger.info("[POST] /api/v1/inference/stop | Stop inference requested")
    try:
        return inference_service.stop_inference()
    except Exception as e:
        logger.error(f"Failed to stop inference: {e}")
        raise HTTPException(status_code=500, detail=f"Failed to stop inference: {e}") from e


@router.post("/api/v1/inference/set-task", response_model=InferenceResponse)
def set_inference_task(
    task: str = Query(..., description="New language instruction / task."),
    inference_service: InferenceService = Depends(get_inference_service),
) -> InferenceResponse:
    """Set the policy task without restarting inference."""
    logger.info(f"[POST] /api/v1/inference/set-task | task={task!r}")
    try:
        return inference_service.set_task(task=task)
    except Exception as e:
        logger.error(f"Failed to set inference task: {e}")
        raise HTTPException(status_code=500, detail=f"Failed to set inference task: {e}") from e
