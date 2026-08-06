"""Centralized FastAPI dependency providers for services and state machine."""

from __future__ import annotations

import time
from collections.abc import Callable
from functools import lru_cache

from fastapi import Depends, HTTPException
from loguru import logger
from sqlalchemy.orm import Session

from configs.data_collection import DataCollectionConfig, load_data_collection_config
from configs.data_recorder import DataRecorderConfig, load_data_recorder_config
from configs.inference import InferenceConfig, load_inference_config
from configs.station import StationConfig, load_station_config
from configs.tasks import TasksConfig, load_tasks_config
from db import get_db
from repos.data_recorder import DataRecorderRepo
from repos.devices import DeviceRepo
from repos.episode_metadata import EpisodeMetadataRepo
from repos.episodes import EpisodeRepo
from repos.tasks import TaskRepo
from services.control_mode import (
    STARTUP_RESET_ATTEMPTS,
    STARTUP_RESET_RETRY_DELAY_S,
    ControlModeService,
    MultiMuxParameterClient,
    MuxParameterClient,
    RosMuxParameterClient,
    StartupResetState,
)
from services.device import DeviceService
from services.episode import EpisodeService
from services.franka_robot import FrankaRobotService
from services.inference import InferenceService
from services.platform import PlatformService
from services.platform_registry import PlatformRegistry, build_platform_registry
from services.platform_ros import build_platform_service
from services.recording import RecordingService
from services.system import SystemService
from services.task import TaskService
from services.teleop import TeleopService
from services.vr_ui_events import UiEventService
from state_machine.franka_workflow import FrankaWorkflowStateMachine
from state_machine.recording import RecordingStateMachine

# Global singleton instances
_robot_service_instance: FrankaRobotService | None = None
_workflow_state_machine_instance: FrankaWorkflowStateMachine | None = None
_recording_state_machine_instance: RecordingStateMachine | None = None
_teleop_service_instance: TeleopService | None = None
_inference_service_instance: InferenceService | None = None
_control_mux_instance: MuxParameterClient | None = None
_control_mode_service_instance: ControlModeService | None = None
_ui_event_service_instance: UiEventService | None = None
_platform_service_instance: PlatformService | None = None
# Shared by the lifespan idle-reset (writer) and ControlModeService (reader): a
# startup reset that never landed must keep the control mode unavailable.
_startup_reset_state = StartupResetState()


def get_data_collection_config() -> DataCollectionConfig:
    """Get the data collection configuration instance."""
    return load_data_collection_config()


@lru_cache
def get_tasks_config() -> TasksConfig:
    """Get the tasks configuration instance.

    Cached to avoid repeated file reads and parsing.
    """
    return load_tasks_config()


def get_data_recorder_repo() -> DataRecorderRepo:
    """Get the data recorder repository instance."""
    config: DataRecorderConfig = load_data_recorder_config()
    return DataRecorderRepo(config)


def get_episode_repo(db: Session = Depends(get_db)) -> EpisodeRepo:
    """Get the episode repository instance."""
    return EpisodeRepo(db)


def get_task_repo(tasks_config: TasksConfig = Depends(get_tasks_config)) -> TaskRepo:
    """Get the task repository instance."""
    return TaskRepo(tasks_config)


def get_device_repo(db: Session = Depends(get_db)) -> DeviceRepo:
    """Get the device repository instance."""
    return DeviceRepo(db)


def get_episode_metadata_repo() -> EpisodeMetadataRepo:
    """Get the episode metadata repository instance."""
    return EpisodeMetadataRepo("/workspace/data/raw_episodes/")


def get_robot_service() -> FrankaRobotService:
    """Get the robot service singleton instance."""
    global _robot_service_instance  # noqa: PLW0603
    if _robot_service_instance is None:
        station_config: StationConfig = load_station_config()
        _robot_service_instance = FrankaRobotService(station_config)
        logger.info("Initialized FrankaRobotService")
    return _robot_service_instance


def get_workflow_state_machine(
    robot_service: FrankaRobotService = Depends(get_robot_service),
) -> FrankaWorkflowStateMachine:
    """Get the state machine instance."""
    global _workflow_state_machine_instance  # noqa: PLW0603
    if _workflow_state_machine_instance is None:
        _workflow_state_machine_instance = FrankaWorkflowStateMachine(robot_service)
        logger.info("Initialized FrankaWorkflowStateMachine")
    return _workflow_state_machine_instance


def get_teleop_service(
    state_machine: FrankaWorkflowStateMachine = Depends(get_workflow_state_machine),
    robot_service: FrankaRobotService = Depends(get_robot_service),
) -> TeleopService:
    """Get the teleop service instance."""
    global _teleop_service_instance  # noqa: PLW0603
    if _teleop_service_instance is None:
        station_config: StationConfig = load_station_config()
        _teleop_service_instance = TeleopService(station_config, state_machine, robot_service)
        logger.info("Initialized TeleopService")
    return _teleop_service_instance


def get_inference_service(
    robot_service: FrankaRobotService = Depends(get_robot_service),
) -> InferenceService:
    """Get the inference service singleton instance."""
    global _inference_service_instance  # noqa: PLW0603
    if _inference_service_instance is None:
        inference_config: InferenceConfig = load_inference_config()
        _inference_service_instance = InferenceService(inference_config, robot_service)
        logger.info("Initialized InferenceService")
    return _inference_service_instance


def get_inference_service_if_enabled(
    robot_service: FrankaRobotService = Depends(get_robot_service),
) -> InferenceService | None:
    """Get the inference service singleton, or ``None`` on a deployment with no policy stack.

    Dependents that must work on every deployment (e.g. ``ControlModeService``) should
    depend on this instead of :func:`get_inference_service` directly: when
    ``embodiment.platform.inference`` is ``False`` (fr3_mobile_duo), this returns ``None``
    without ever constructing an ``InferenceService`` — resolving the control-mode
    dependency chain must not build inference machinery on a deployment that declares none.
    """
    if not get_platform_registry().inference_enabled:
        return None
    return get_inference_service(robot_service=robot_service)


@lru_cache
def get_platform_registry() -> PlatformRegistry:
    """Get the process-wide platform registry derived from station config."""
    return build_platform_registry(load_station_config())


def get_platform_service(
    robot_service: FrankaRobotService = Depends(get_robot_service),
) -> PlatformService:
    """Get the process-wide platform service singleton.

    Raises:
        RuntimeError: If ``robot_service.node`` is ``None`` (ROS not connected yet).
            Callers on the request path should prefer ``get_platform_service_or_503``,
            which turns this into a clean per-request error instead of an unhandled
            exception; the lifespan startup call wraps this one directly so a
            degraded ROS start logs a warning instead of aborting the app.
    """
    global _platform_service_instance  # noqa: PLW0603
    if _platform_service_instance is None:
        _platform_service_instance = build_platform_service(get_platform_registry(), robot_service)
        logger.info("Initialized PlatformService")
    return _platform_service_instance


def get_platform_service_or_503(
    robot_service: FrankaRobotService = Depends(get_robot_service),
) -> PlatformService:
    """Resolve the platform service, or fail this one request with a clean 503.

    ``get_platform_service`` raises ``RuntimeError`` when the ROS node isn't
    connected (degraded start, or a later disconnect). That raise happens during
    dependency resolution, before a route's own function body would run, so a
    route can't catch it with its own try/except — it must be translated here
    instead. Raising ``HTTPException`` from inside a dependency function is a
    standard FastAPI pattern (e.g. auth dependencies) and is handled the same as
    raising it from the route itself.
    """
    try:
        return get_platform_service(robot_service=robot_service)
    except RuntimeError as exc:
        raise HTTPException(status_code=503, detail=f"Platform service unavailable: {exc}") from exc


def get_control_mux(
    robot_service: FrankaRobotService = Depends(get_robot_service),
) -> MuxParameterClient:
    """Get the process-wide mux client, fanned out across every declared arm."""
    global _control_mux_instance  # noqa: PLW0603
    if _control_mux_instance is None:
        registry = get_platform_registry()
        _control_mux_instance = MultiMuxParameterClient(
            {arm.name: RosMuxParameterClient(robot_service, arm.mux_node) for arm in registry.arms}
        )
    return _control_mux_instance


def reset_control_mux_to_idle(
    robot_service: FrankaRobotService,
    attempts: int = STARTUP_RESET_ATTEMPTS,
    retry_delay_s: float = STARTUP_RESET_RETRY_DELAY_S,
    sleep: Callable[[float], None] = time.sleep,
) -> bool:
    """Force every declared arm's mux to idle at startup; report whether it landed.

    A backend restart must never inherit an armed source, so this is attempted for
    every arm the registry declares, retrying over roughly ten seconds: both building
    the clients (ROS node not connected yet) and reaching a mux node that is starting
    alongside this container raise, and DDS discovery routinely needs more than the
    one-second service timeout of a single attempt.

    After the retries it degrades rather than raising, in the same way
    :func:`main._init_platform_service_or_warn` does — a lifespan exception is fatal
    to app startup, and aborting the whole backend leaves the operator with nothing.
    Degrading is only safe because the failure is recorded in the process-wide
    :class:`StartupResetState`: ``ControlModeService.status()`` then reports
    ``available=False`` until an ``idle`` write actually lands, so no *mode-guarded*
    operation (start teleop, start recording, start inference) can run against a mux
    this process never proved it can drive.

    That guard is not universal, and the gap is deliberate: the platform engage and
    fault-reset endpoints write the mux directly (``services/platform.py``) without
    consulting ``ControlModeService.status()``, so they still act while this state is
    unconfirmed. Their safety envelope is a different one — the per-arm controller
    coordinator state machine, which refuses transitions from a bad state, plus the
    per-arm locks serializing those sequences — not the control-mode availability
    flag. Do not read this docstring as a claim that nothing can touch the mux.

    ``sleep`` is injected only so tests do not spend the real retry budget.

    Returns:
        ``True`` if every arm's mux accepted idle, ``False`` if it degraded.
    """
    last_error: Exception | None = None
    for attempt in range(1, attempts + 1):
        try:
            get_control_mux(robot_service=robot_service).set_active_source("idle")
        except Exception as e:
            last_error = e
            logger.warning(
                "Startup control-mux idle reset attempt {}/{} failed: {}", attempt, attempts, e
            )
            if attempt < attempts:
                sleep(retry_delay_s)
            continue
        _startup_reset_state.mark_confirmed()
        return True

    reason = f"{attempts} attempts failed, last error: {last_error}"
    _startup_reset_state.mark_unconfirmed(reason)
    logger.error(
        "Could not force every arm's control mux to idle at startup ({}); "
        "control mode will report unavailable until an IDLE selection succeeds",
        reason,
    )
    return False


def get_ui_event_service() -> UiEventService:
    """Get the process-wide VR UI event backlog."""
    global _ui_event_service_instance  # noqa: PLW0603
    if _ui_event_service_instance is None:
        _ui_event_service_instance = UiEventService()
    return _ui_event_service_instance


def get_episode_service(
    data_recorder_repo: DataRecorderRepo = Depends(get_data_recorder_repo),
    episode_repo: EpisodeRepo = Depends(get_episode_repo),
    episode_metadata_repo: EpisodeMetadataRepo = Depends(get_episode_metadata_repo),
    task_repo: TaskRepo = Depends(get_task_repo),
    device_repo: DeviceRepo = Depends(get_device_repo),
) -> EpisodeService:
    """Get the episode service instance."""
    station_config: StationConfig = load_station_config()
    return EpisodeService(
        data_recorder_repo,
        episode_repo,
        episode_metadata_repo,
        task_repo,
        device_repo,
        station_config,
    )


def get_recording_state_machine(
    episode_service: EpisodeService = Depends(get_episode_service),
    data_recorder_repo: DataRecorderRepo = Depends(get_data_recorder_repo),
) -> RecordingStateMachine:
    """Get the state machine instance."""
    global _recording_state_machine_instance  # noqa: PLW0603
    if _recording_state_machine_instance is None:
        _recording_state_machine_instance = RecordingStateMachine(episode_service, data_recorder_repo)
        logger.info("Initialized RecordingStateMachine")
    return _recording_state_machine_instance


def get_control_mode_service(
    mux: MuxParameterClient = Depends(get_control_mux),
    teleop_service: TeleopService = Depends(get_teleop_service),
    inference_service: InferenceService | None = Depends(get_inference_service_if_enabled),
    recording_state_machine: RecordingStateMachine = Depends(get_recording_state_machine),
) -> ControlModeService:
    """Get the serialized runtime control-mode service."""
    global _control_mode_service_instance  # noqa: PLW0603
    if _control_mode_service_instance is None:
        _control_mode_service_instance = ControlModeService(
            mux=mux,
            teleop_service=teleop_service,
            inference_service=inference_service,
            recording_state_machine=recording_state_machine,
            startup_reset=_startup_reset_state,
        )
    return _control_mode_service_instance


def shutdown_control_mode_service() -> None:
    """Stop the control-mode status refresher if the service was constructed."""
    if _control_mode_service_instance is not None:
        _control_mode_service_instance.shutdown()


def get_recording_service(
    state_machine: RecordingStateMachine = Depends(get_recording_state_machine),
    data_recorder_repo: DataRecorderRepo = Depends(get_data_recorder_repo),
    teleop_service: TeleopService = Depends(get_teleop_service),
) -> RecordingService:
    """Get the recording service instance."""
    return RecordingService(
        state_machine,
        data_recorder_repo,
        teleop_service,
    )


def get_device_service(
    device_repo: DeviceRepo = Depends(get_device_repo),
    config: DataCollectionConfig = Depends(get_data_collection_config),
) -> DeviceService:
    """Get the device service instance."""
    return DeviceService(device_repo, config)


def get_task_service(
    task_repo: TaskRepo = Depends(get_task_repo),
    config: DataCollectionConfig = Depends(get_data_collection_config),
) -> TaskService:
    """Get the task service instance."""
    return TaskService(task_repo, config)


def get_system_service(
    recording_sm: RecordingStateMachine = Depends(get_recording_state_machine),
    workflow_sm: FrankaWorkflowStateMachine = Depends(get_workflow_state_machine),
    episode_repo: EpisodeRepo = Depends(get_episode_repo),
    control_mode_service: ControlModeService = Depends(get_control_mode_service),
) -> SystemService:
    """Get the system service instance."""
    station_config: StationConfig = load_station_config()
    return SystemService(recording_sm, workflow_sm, episode_repo, station_config, control_mode_service)
