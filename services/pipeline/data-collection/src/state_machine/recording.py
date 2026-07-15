from typing import Any
from uuid import UUID

import threading
from loguru import logger
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from statemachine import Event, State, StateMachine

from helpers.rclpy_guard import safe_init
from models.db import EpisodeLabelDB, EpisodeStatusDB
from repos.data_recorder import DataRecorderRepo
from services.episode import EpisodeService


class RecordingStateMachine(StateMachine):
    """State machine for the recording mechanism.

    This state machine manages the transitions between different states
    when recording episodes: IDLE, RECORDING, and REVIEWING.
    Thread safety is provided by ``python-statemachine``'s built-in processing
    lock (available since 3.x).
    """

    def __init__(self, episode_service: EpisodeService, data_recorder_repo: DataRecorderRepo, **kwargs: Any) -> None:  # noqa: ANN401
        """Initialize the RecordingStateMachine with required service dependencies."""
        self.episode_service = episode_service
        self.data_recorder_repo = data_recorder_repo
        self.current_episode_id: UUID | None = None
        super().__init__(**kwargs)
        self._review_node: Node | None = None
        self._review_executor: MultiThreadedExecutor | None = None
        self._review_thread: threading.Thread | None = None
        self._start_review_button_listener()

    def _start_review_button_listener(self) -> None:
        """Subscribe to Quest A/B review events.

        franka-vr publishes rising-edge events on A/B. We only act on them while
        a stopped recording is in REVIEWING, so accidental presses during teleop
        or recording cannot save/discard an episode.
        """
        try:
            safe_init()
            self._review_node = Node("recording_review_buttons")
            self._review_node.create_subscription(String, "/fr3/leader/vr/review_event", self._on_review_event, 10)
            self._review_executor = MultiThreadedExecutor()
            self._review_executor.add_node(self._review_node)
            self._review_thread = threading.Thread(target=self._review_executor.spin, daemon=True)
            self._review_thread.start()
            logger.info("Recording review button listener started on /fr3/leader/vr/review_event")
        except Exception as e:
            logger.error(f"Failed to start recording review button listener: {e}")

    def _on_review_event(self, msg: String) -> None:
        event = msg.data.strip().lower()
        if self.current_state.name != "REVIEWING":
            logger.info(f"Ignoring review button event {event!r} while state={self.current_state.name}")
            return
        try:
            if event == "save":
                self.save(EpisodeLabelDB.REVIEW_SUCCESS, ["tracker_a", "successful"])
                logger.info("Tracker A saved the reviewed episode")
            elif event == "discard":
                self.discard()
                logger.info("Tracker B discarded the reviewed episode")
            else:
                logger.warning(f"Unknown review button event: {event!r}")
        except Exception as e:
            logger.error(f"Failed to handle review button event {event!r}: {e}")

    def after_transition(self, event: str, source: State, target: State) -> None:
        """Procedure called after every state transition."""
        logger.info(f"State transition: {source.id} -> {target.id} [event: {event}]")

    # Define states
    idle = State("IDLE", initial=True)
    recording = State("RECORDING")
    reviewing = State("REVIEWING")

    # Define events
    start_recording = Event(idle.to(recording))
    stop_recording = Event(recording.to(reviewing))
    save = Event(reviewing.to(idle))
    discard = Event(reviewing.to(idle))

    def before_start_recording(self, episode_id: UUID, task_id: UUID) -> None:
        """Create the episode in the database and start the data recorder."""
        self.current_episode_id = episode_id
        try:
            self.episode_service.create_episode(task_id, episode_id)
            # Start recording current episode
            recorder_response = self.data_recorder_repo.start_recording(episode_id)
            if recorder_response.status != "success":
                raise Exception(f"DataRecorder failed to start recording: {recorder_response.message}")
            # Update the status of the episode to recording
            self.episode_service.update_episode(episode_id, status=EpisodeStatusDB.RECORDING, message="")
        except Exception as e:
            self.current_episode_id = None
            try:
                self.episode_service.update_episode(episode_id, status=EpisodeStatusDB.ERROR, message=str(e))
            except Exception as update_err:
                logger.error(f"Failed to update episode status to ERROR for {episode_id}: {update_err}")
            raise

    def before_stop_recording(self) -> None:
        """Stop the data recorder and update the episode status to RECORDED."""
        episode_id = self.current_episode_id
        try:
            recorder_response = self.data_recorder_repo.stop_recording(episode_id)
            if recorder_response.status != "success":
                raise Exception(f"DataRecorder failed to stop recording: {recorder_response.message}")
            # Update entry in the database
            updated_episode = self.episode_service.update_episode(
                episode_id, status=EpisodeStatusDB.RECORDED, message=""
            )
            # Update episode metadata file
            self.episode_service.update_episode_metadata(
                episode_id, status=updated_episode.status, message=updated_episode.message
            )
            logger.info(f"Successfully stopped recording for episode {episode_id}")
        except Exception as e:
            try:
                self.episode_service.update_episode(episode_id, status=EpisodeStatusDB.ERROR, message=str(e))
            except Exception as update_err:
                logger.error(f"Failed to update episode status to ERROR for {episode_id}: {update_err}")
            raise

    def before_save(self, label: EpisodeLabelDB, tags: list[str]) -> None:
        """Persist the reviewed episode with a label and tags, then clear the current episode."""
        episode_id = self.current_episode_id
        try:
            self.episode_service.update_episode(
                episode_id, status=EpisodeStatusDB.SAVED, message="", label=label, tags=tags
            )
            self.episode_service.update_episode_metadata(
                episode_id, status=EpisodeStatusDB.SAVED, message="", label=label, tags=tags
            )
            self.current_episode_id = None
            logger.info(f"Episode {episode_id} saved successfully with label {label} and tags {tags}")
        except Exception as e:
            try:
                self.episode_service.update_episode(episode_id, status=EpisodeStatusDB.ERROR, message=str(e))
            except Exception as update_err:
                logger.error(f"Failed to update episode status to ERROR for {episode_id}: {update_err}")
            raise

    def before_discard(self) -> None:
        """Delete the recording and mark the episode as DISCARDED."""
        episode_id = self.current_episode_id
        try:
            recorder_response = self.data_recorder_repo.delete_recording(episode_id)
            if recorder_response.status != "success":
                raise Exception(f"DataRecorder failed to delete recording: {recorder_response.message}")
            # Update database entry
            updated_episode = self.episode_service.update_episode(
                episode_id, status=EpisodeStatusDB.DISCARDED, message=""
            )
            # Update episode metadata file
            self.episode_service.update_episode_metadata(episode_id, status=updated_episode.status)
            self.current_episode_id = None
            logger.info(f"Episode {episode_id} discarded successfully")
        except Exception as e:
            try:
                self.episode_service.update_episode(episode_id, status=EpisodeStatusDB.ERROR, message=str(e))
            except Exception as update_err:
                logger.error(f"Failed to update episode status to ERROR for {episode_id}: {update_err}")
            raise
