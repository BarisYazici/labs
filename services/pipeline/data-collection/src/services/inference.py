"""Inference control service logic.

Provides the business logic for starting/stopping the franka_policy ROS2 node
and selecting an inference-server target. ROS2 service calls are delegated to
:class:`FrankaRobotService`; this service only tracks the active inference state
and the selected target/task.
"""

from __future__ import annotations

import threading
from typing import NoReturn

from loguru import logger

from configs.inference import InferenceConfig
from models.inference import (
    InferenceConfigResponse,
    InferenceResponse,
    InferenceStatusResponse,
    InferenceTarget,
)
from services.franka_robot import FrankaRobotService
from services.reachability import ReachabilityCache, parse_endpoint, probe_tcp


class InferenceService:
    """Service for controlling policy inference on the franka_policy node."""

    def __init__(self, config: InferenceConfig, robot_service: FrankaRobotService) -> None:
        """Initialize the inference service.

        Args:
            config: The inference target registry configuration.
            robot_service: Robot service used for the underlying ROS2 calls.
        """
        self.config: InferenceConfig = config
        self.robot_service: FrankaRobotService = robot_service
        self._lock: threading.Lock = threading.Lock()
        self._is_active: bool = False
        self._current_target: str | None = None
        self._current_task: str | None = None
        self._last_message: str | None = None
        self._reachability = ReachabilityCache(probe=self._probe_target)

    def _fail(self, message: str) -> NoReturn:
        """Record a failure in last_message (visible to the polled UI) and raise."""
        logger.error(message)
        with self._lock:
            self._last_message = message
        raise RuntimeError(message)

    def get_config(self) -> InferenceConfigResponse:
        """Return the inference target registry with per-target reachability.

        ``reachable`` is best-effort and non-blocking: local targets are always
        ``True``; remote targets read the same background-refreshed
        :class:`ReachabilityCache` used by :meth:`status` (pessimistic ``False``
        until the first probe lands, refreshed at most every TTL). The registry
        objects themselves are never mutated — per-request copies are returned.
        """
        return InferenceConfigResponse(
            default_target=self.config.default_target,
            targets=[
                target.model_copy(update={"reachable": self._target_reachable(target)})
                for target in self.config.targets
            ],
        )

    def _target_reachable(self, target: InferenceTarget) -> bool:
        """Best-effort reachability for one registered target (cached, non-blocking)."""
        if target.type == "local" or target.endpoint == "fake":
            return True
        return self._reachability.get(target.name)

    def start_inference(self, target: str, task: str) -> InferenceResponse:
        """Start policy inference against the given target with the given task.

        Resolves the target, sets the ``endpoint`` and ``task`` ROS2 parameters
        on the franka_policy node (best-effort) and then triggers the
        ``start_policy`` service. The ``endpoint`` parameter is best-effort: a
        failure to set it is logged but does not prevent ``start_policy``.

        Args:
            target: The name of a registered inference target.
            task: The language instruction / task to run.

        Returns:
            InferenceResponse: Result of the start operation.

        Raises:
            ValueError: If the target is not registered.
            RuntimeError: If the underlying ``start_policy`` call fails.
        """
        resolved = self.config.get_target(target)
        if resolved is None:
            available = [t.name for t in self.config.targets]
            raise ValueError(f"Unknown inference target {target!r}; available: {available}")

        logger.info(f"Starting inference: target={target!r} endpoint={resolved.endpoint!r} task={task!r}")

        try:
            results = self.robot_service.set_policy_params(
                endpoint=resolved.endpoint, task=task, namespace=self.config.namespace
            )
        except Exception as e:
            self._fail(
                "Policy service unavailable — start the stack with the inference "
                f"profile (task start-droid-inference): {e}"
            )
        if not results.get("task", False):
            self._fail("Policy node rejected the 'task' parameter")
        if not results.get("endpoint", False):
            # Older nodes may not declare 'endpoint' yet — still best-effort.
            logger.warning("Could not set 'endpoint' param (node may not support it yet); continuing")

        # Ensure the follower controller is active BEFORE engaging the policy.
        # Otherwise the policy engages but the arm stays in gravity compensation
        # (the coordinator's READY state ignores the policy's joint targets), so
        # "Start Inference" appeared to hang in gravity comp. ensure_operating
        # drives the coordinator to FOLLOWING (idempotent if already there).
        try:
            self.robot_service.ensure_operating()
        except Exception as e:
            self._fail(f"Robot coordinator did not reach FOLLOWING (arm would stay in gravity comp): {e}")

        try:
            self.robot_service.trigger_policy_inference("start", namespace=self.config.namespace)
        except Exception as e:
            self._fail(f"start_policy failed: {e}")

        with self._lock:
            self._is_active = True
            self._current_target = target
            self._current_task = task
            self._last_message = f"Inference started on '{target}'"

        return InferenceResponse(status="success", message=f"Inference started on '{target}'")

    def stop_inference(self) -> InferenceResponse:
        """Stop policy inference via the ``stop_policy`` service and mark inactive.

        Returns:
            InferenceResponse: Result of the stop operation.

        Raises:
            RuntimeError: If the underlying ``stop_policy`` call fails.
        """
        logger.info("Stopping inference")
        with self._lock:
            tracked_active = self._is_active
        if not tracked_active and not self.robot_service.is_policy_service_ready(self.config.namespace):
            with self._lock:
                self._last_message = "Inference already stopped"
            return InferenceResponse(status="success", message="Inference already stopped")
        try:
            self.robot_service.trigger_policy_inference("stop", namespace=self.config.namespace)
        except Exception as e:
            self._fail(f"stop_policy failed: {e}")

        with self._lock:
            self._is_active = False
            self._last_message = "Inference stopped"

        return InferenceResponse(status="success", message="Inference stopped")

    def set_task(self, task: str) -> InferenceResponse:
        """Set the ``task`` ROS2 parameter and update the tracked task.

        The endpoint of the current target (or the default target) is re-sent
        alongside the task to satisfy the shared ``set_policy_params`` signature;
        re-setting the same endpoint is idempotent.

        Args:
            task: The new language instruction / task.

        Returns:
            InferenceResponse: Result of the set-task operation.

        Raises:
            RuntimeError: If the underlying parameter service is unavailable.
        """
        target_name = self._current_target or self.config.default_target
        resolved = self.config.get_target(target_name)
        if resolved is None:
            self._fail(
                f"Inference target {target_name!r} is unavailable; "
                "refusing to substitute a fake endpoint"
            )
        endpoint = resolved.endpoint

        logger.info(f"Setting inference task to {task!r}")
        try:
            results = self.robot_service.set_policy_params(
                endpoint=endpoint, task=task, namespace=self.config.namespace
            )
        except Exception as e:
            self._fail(f"Failed to set policy parameters: {e}")
        if not results.get("task", False):
            self._fail("Policy node rejected the 'task' parameter")

        with self._lock:
            self._current_task = task
            self._last_message = f"Task set to '{task}'"

        return InferenceResponse(status="success", message=f"Task set to '{task}'")

    def is_active(self) -> bool:
        """Return the tracked active flag with no ROS round-trip.

        Cheap reconcile hook for callers (e.g. the control-mode teardown path)
        that must know whether a policy is running without paying for a service
        readiness probe.
        """
        with self._lock:
            return self._is_active

    def status(self) -> InferenceStatusResponse:
        """Return the tracked inference state plus a reachability probe.

        ``server_reachable`` is served from a background-refreshed cache
        (:class:`ReachabilityCache`), so it may lag up to ``ttl_s`` (5 s)
        behind reality and reads ``False`` for the first ~probe-RTT after
        process start. This trades a little staleness for never blocking
        the 200 ms status poll on a TCP connect. Reachability results are
        cached with a TTL, so a node restart (up or down) may take up to
        one TTL interval to be reflected here.

        Returns:
            InferenceStatusResponse: The current state and a best-effort
            ``server_reachable`` flag for the current target endpoint.
        """
        node_ready = self.robot_service.is_policy_service_ready(self.config.namespace)
        with self._lock:
            if self._is_active and not node_ready:
                self._is_active = False
                self._last_message = "franka_policy node unavailable — inference marked stopped"
            is_active = self._is_active
            current_target = self._current_target
            current_task = self._current_task
            last_message = self._last_message

        reachable = self._reachability.get(current_target or self.config.default_target)

        return InferenceStatusResponse(
            is_active=is_active,
            current_target=current_target,
            current_task=current_task,
            server_reachable=reachable,
            last_message=last_message,
        )

    def _probe_target(self, target_name: str) -> bool:
        """Blocking probe for one target (runs on the cache's refresh thread)."""
        resolved = self.config.get_target(target_name)
        if resolved is None:
            return False
        if resolved.type == "local" or resolved.endpoint == "fake":
            return True
        host, port = parse_endpoint(resolved.endpoint)
        if host is None or port is None:
            return False
        return probe_tcp(host, port)
