from __future__ import annotations

import os
from collections.abc import AsyncGenerator
from contextlib import asynccontextmanager

import uvicorn
from dotenv import load_dotenv
from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware
from loguru import logger

from configs.cors import CORSConfig, load_cors_config
from configs.data_collection import DataCollectionConfig, load_data_collection_config
from configs.logger import LoggerConfig, load_logger_config
from configs.station import StationConfig, load_station_config
from db import wait_for_db
from dependencies import (
    get_inference_service,
    get_platform_registry,
    get_platform_service,
    get_robot_service,
    get_teleop_service,
    get_ui_event_service,
    get_workflow_state_machine,
    reset_control_mux_to_idle,
    shutdown_control_mode_service,
)
from helpers.logging import setup_logging
from helpers.rclpy_guard import is_initialized, safe_init, safe_shutdown
from repos.devices import DeviceRepo
from routers import include_routers
from services.device_monitor import DeviceMonitor
from services.franka_robot import FrankaRobotService
from services.vr_ui_event_relay import UiEventRelay
from state_machine.franka_workflow import FrankaWorkflowStateMachine


def _init_platform_service_or_warn(robot_service: FrankaRobotService) -> None:
    """Build the platform service at startup, tolerating a degraded ROS start.

    ``robot_service.node`` can be ``None`` (deliberately tolerated by
    ``BaseRobotService._initialize_ros2``); a lifespan exception is fatal to app
    startup, unlike a request-time exception, so this must not let
    ``get_platform_service``'s ``RuntimeError`` propagate. Leave the platform
    service unbuilt: the platform handler retries per request and reports a
    clean 503 (``get_platform_service_or_503``) until ROS becomes available.
    """
    try:
        get_platform_service(robot_service=robot_service)
    except RuntimeError as e:
        logger.warning(f"Platform service unavailable at startup, will retry per request: {e}")


@asynccontextmanager
async def lifespan(app: FastAPI) -> AsyncGenerator[None, None]:
    """Async lifespan context manager for FastAPI."""
    # Initialize singletons
    robot_service: FrankaRobotService = get_robot_service()
    workflow_state_machine: FrankaWorkflowStateMachine = get_workflow_state_machine(robot_service=robot_service)
    get_teleop_service(state_machine=workflow_state_machine, robot_service=robot_service)
    if get_platform_registry().inference_enabled:
        get_inference_service(robot_service=robot_service)
    _init_platform_service_or_warn(robot_service)
    ui_event_service = get_ui_event_service()

    logger.info("Waiting for database to be available before startup")

    # Initialize ROS at lifespan startup
    try:
        safe_init()
        logger.info("rclpy initialized at application startup: {}", is_initialized())
    except Exception as e:
        logger.error("Failed to initialize rclpy during app startup: {}", e)
        raise

    # A backend restart must never inherit an armed source. Each arm's mux is the
    # authority for that arm, so force every declared arm's parameter to idle before
    # serving requests (best-effort; see reset_control_mux_to_idle).
    reset_control_mux_to_idle(robot_service)

    ui_event_relay = UiEventRelay(ui_event_service)
    monitor: DeviceMonitor | None = None

    try:
        ui_event_relay.start()

        # Block until DB is available
        wait_for_db()

        # Start thread for monitoring devices
        logger.info("Database available, starting device monitor daemon thread")
        config: DataCollectionConfig = load_data_collection_config()
        station_config: StationConfig = load_station_config()
        monitor = DeviceMonitor(config, station_config, repo_factory=lambda db: DeviceRepo(db))
        monitor.start(app)
        yield
    finally:
        logger.info("Exiting application lifespan: stopping device monitor")
        if monitor is not None:
            try:
                monitor.stop()
            except Exception as e:
                logger.error("Error while stopping device monitor: {}", e)

        try:
            ui_event_relay.stop()
        except Exception as e:
            logger.error("Error while stopping VR UI event relay: {}", e)

        try:
            shutdown_control_mode_service()
        except Exception as e:
            logger.error("Error while stopping control-mode status refresher: {}", e)

        # Shutdown rclpy if running.
        try:
            safe_shutdown()
            logger.info("rclpy shutdown at application shutdown")
        except Exception as e:
            logger.error("Error shutting down rclpy during app shutdown: {}", e)

        logger.info("Exiting application lifespan: shutdown complete")


app: FastAPI = FastAPI(
    title="Data Collection",
    description="Data Collection Service",
    version="0.1.0",
    lifespan=lifespan,
)

# Load CORS configuration
cors_config: CORSConfig = load_cors_config()
logger.info(f"Loaded CORS configuration: {cors_config}")

# Add CORS middleware with explicit configuration
app.add_middleware(
    CORSMiddleware,
    allow_origins=cors_config.allow_origins,
    allow_credentials=cors_config.allow_credentials,
    allow_methods=cors_config.allow_methods,
    allow_headers=cors_config.allow_headers,
    expose_headers=cors_config.expose_headers,
    max_age=cors_config.max_age,
)

# Mounting is registry-gated: a deployment with no policy stack (fr3_mobile_duo)
# must not expose /api/v1/inference/* at all.
include_routers(app, inference_enabled=get_platform_registry().inference_enabled)


@app.get("/", tags=["Root"])
def read_root() -> dict[str, str]:
    """Root endpoint that returns basic service info."""
    return {
        "service": "Data Collection",
        "version": "0.1.0",
        "status": "operational",
    }


if __name__ == "__main__":
    # Load environment variables
    load_dotenv()

    # Load configuration
    config: DataCollectionConfig = load_data_collection_config()
    logger.info(f"Loaded data collection config: {config}")
    logger_config: LoggerConfig = load_logger_config()
    logger.info(f"Loaded logger config: {logger_config}")

    # Setup logging
    setup_logging(logger_config)
    logger.info("Logging is set up")

    # Run the app
    uvicorn.run(
        "main:app",
        host=config.url.rsplit(":", 1)[0],
        port=int(config.url.rsplit(":", 1)[1]),
        reload=os.getenv("RELOAD", "false").lower() == "true",
        access_log=False,
    )
