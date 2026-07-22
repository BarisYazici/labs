"""ROS subscription lifecycle for VR UI navigation events."""

from __future__ import annotations

import threading

from loguru import logger
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from services.vr_ui_events import UiEventService

UI_EVENT_TOPIC = "/fr3/leader/vr/ui_event"


class UiEventRelay:
    """Subscribe to VR UI events without owning the global rclpy context."""

    def __init__(self, event_service: UiEventService) -> None:
        """Create a relay backed by the supplied event service."""
        self._event_service = event_service
        self._executor: MultiThreadedExecutor | None = None
        self._node: Node | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        """Start the ROS subscription after the application initialized rclpy."""
        if self._node is not None:
            return

        node = Node("vr_ui_event_relay")
        node.create_subscription(String, UI_EVENT_TOPIC, self._on_event, 10)
        executor = MultiThreadedExecutor()
        executor.add_node(node)

        self._node = node
        self._executor = executor
        self._thread = threading.Thread(target=self._spin, name="vr-ui-event-relay", daemon=True)
        self._thread.start()
        logger.info("VR UI event relay started on {}", UI_EVENT_TOPIC)

    def stop(self) -> None:
        """Stop the executor and destroy this relay's node before global shutdown."""
        executor, thread, node = self._executor, self._thread, self._node
        self._executor = None
        self._thread = None
        self._node = None

        if executor is not None:
            executor.shutdown(timeout_sec=1.0)
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)
        if node is not None:
            node.destroy_node()

    def _spin(self) -> None:
        """Spin the relay executor until it is stopped."""
        executor = self._executor
        if executor is None:
            return
        try:
            executor.spin()
        except Exception as error:
            logger.error("VR UI event relay executor stopped unexpectedly: {}", error)

    def _on_event(self, message: String) -> None:
        """Store valid navigation events received from the VR publisher."""
        if self._event_service.ingest(message.data) is None:
            logger.warning("Ignoring unsupported VR UI event: {!r}", message.data)
