"""Serialized, fail-closed runtime control-source selection."""

from __future__ import annotations

import contextlib
import threading
import time
from collections.abc import Callable
from typing import TYPE_CHECKING, Any, Protocol, TypeVar, cast

import rclpy.client  # type: ignore
from loguru import logger
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue  # type: ignore
from rcl_interfaces.srv import GetParameters, SetParametersAtomically  # type: ignore

from models.control_mode import ControlMode, ControlModeResponse
from services.franka_robot import FrankaRobotService

if TYPE_CHECKING:
    from services.inference import InferenceService
    from services.teleop import TeleopService
    from state_machine.recording import RecordingStateMachine

MODE_TO_SOURCE: dict[ControlMode, str] = {
    ControlMode.IDLE: "idle",
    ControlMode.TELEOP: "vr",
    ControlMode.INFERENCE: "policy",
}
SOURCE_TO_MODE = {source: mode for mode, source in MODE_TO_SOURCE.items()}
# Reported when a multi-arm deployment's muxes disagree. Deliberately absent from
# SOURCE_TO_MODE so ControlModeService.status() fails closed (available=False).
MIXED_SOURCE: str = "mixed"
T = TypeVar("T")

# The mux services are local DDS endpoints; healthy round-trips are milliseconds,
# so keep timeouts short to avoid stacking multi-second stalls on the UI path.
MUX_SERVICE_TIMEOUT_S = 1.0
MUX_RESPONSE_TIMEOUT_S = 2.0
# Background status cache: how often to poll the mux and when a cached value is
# considered too old to trust (mux presumed unavailable / degraded).
MUX_STATUS_REFRESH_INTERVAL_S = 1.0
MUX_STATUS_STALE_S = 3.0
# Startup idle-reset retry budget. DDS discovery and a mux node that starts
# alongside the backend can easily take several seconds, so retry before giving
# up: 4 attempts with 2s between them (~10s including the per-attempt service
# timeouts) covers ordinary container-start races.
STARTUP_RESET_ATTEMPTS = 4
STARTUP_RESET_RETRY_DELAY_S = 2.0


class ControlModeConflict(RuntimeError):  # noqa: N818
    """A requested operation is blocked by the current control mode or state."""


class StartupResetState:
    """Process-wide record of whether the startup idle-reset was ever confirmed.

    The hazard this closes: the backend can restart on its own while the mux keeps
    running, armed at ``vr``/``policy``. If the startup reset never lands (mux not
    discovered yet), the background refresher reads that *inherited* armed source a
    second later and would otherwise report it as a perfectly available TELEOP /
    INFERENCE mode — a mode this backend never commanded and whose teleop/policy
    nodes it does not own. While this state is unconfirmed, ``ControlModeService``
    reports ``available=False``, so every mode-guarded operation is refused.

    The flag is sticky: only a successful ``idle`` write (an operator-driven
    ``set_mode``, a rollback, or a later successful reset) clears it, because that
    write is the proof that this process can actually drive the mux.
    """

    def __init__(self) -> None:
        """Start out confirmed; the startup path marks it unconfirmed on failure."""
        self._lock = threading.Lock()
        self._reason: str | None = None

    @property
    def unconfirmed_reason(self) -> str | None:
        """Why the startup idle-reset is unconfirmed, or ``None`` when it is fine."""
        with self._lock:
            return self._reason

    def mark_unconfirmed(self, reason: str) -> None:
        """Record that this process could not force the mux to idle."""
        with self._lock:
            self._reason = reason

    def mark_confirmed(self) -> None:
        """Record a successful ``idle`` write; clears any unconfirmed reason."""
        with self._lock:
            self._reason = None


class MuxParameterClient(Protocol):
    """Small testable interface around the mux parameter services."""

    def get_active_source(self) -> str:
        """Return the mux's authoritative active source."""

    def set_active_source(self, source: str) -> None:
        """Atomically set the mux's active source."""


class RosMuxParameterClient:
    """ROS implementation of the mux parameter interface."""

    def __init__(self, robot_service: FrankaRobotService, mux_node: str) -> None:
        """Create parameter clients on the robot service's persistent ROS node.

        ``mux_node`` is the arm's fully-qualified mux node name, supplied by the
        platform registry (e.g. ``/fr3/control_source_mux``) — never hardcoded, so
        a left/right deployment reaches each arm's own mux.
        """
        if robot_service.node is None:
            raise RuntimeError(
                f"ROS2 node unavailable; cannot connect to control source mux {mux_node}"
            )
        self._node = robot_service.node
        self._mux_node = mux_node
        self._get_client: rclpy.client.Client = self._node.create_client(
            GetParameters, f"{mux_node}/get_parameters"
        )
        self._set_client: rclpy.client.Client = self._node.create_client(
            SetParametersAtomically, f"{mux_node}/set_parameters_atomically"
        )
        # Serialize all mux I/O: the background status refresher (reads) and mode
        # transitions (writes + read-back) run on different threads, and rclpy
        # clients are not safe for concurrent call_async on the same object.
        self._io_lock = threading.Lock()

    @staticmethod
    def _call(
        client: rclpy.client.Client,
        request: object,
        service_timeout_s: float = MUX_SERVICE_TIMEOUT_S,
        response_timeout_s: float = MUX_RESPONSE_TIMEOUT_S,
    ) -> object:
        if not client.wait_for_service(timeout_sec=service_timeout_s):
            raise RuntimeError(f"Control source mux service unavailable: {client.srv_name}")
        completed = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _future: completed.set())
        completed.wait(timeout=response_timeout_s)
        if not future.done():
            raise RuntimeError(f"Control source mux service timed out: {client.srv_name}")
        return future.result()

    def get_active_source(self) -> str:
        """Read the mux's active_source parameter."""
        request = GetParameters.Request()
        request.names = ["active_source"]
        with self._io_lock:
            response = cast(Any, self._call(self._get_client, request))
        if len(response.values) != 1:
            raise RuntimeError(
                f"Control source mux {self._mux_node} returned no active_source parameter"
            )
        value = response.values[0]
        if value.type != ParameterType.PARAMETER_STRING:
            raise RuntimeError(f"Control source mux {self._mux_node} active_source is not a string")
        return str(value.string_value)

    def set_active_source(self, source: str) -> None:
        """Atomically update the mux's active_source parameter."""
        request = SetParametersAtomically.Request()
        request.parameters = [
            Parameter(
                name="active_source",
                value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=source),
            )
        ]
        with self._io_lock:
            response = cast(Any, self._call(self._set_client, request))
        if not response.result.successful:
            reason = response.result.reason or "mux rejected active_source"
            # Deliberately does NOT name the node: MultiMuxParameterClient prefixes the
            # arm on a multi-arm deployment, and a single-arm one re-raises this
            # verbatim, so fr3_droid's operator-visible text is unchanged.
            raise RuntimeError(f"Failed to select mux source {source!r}: {reason}")


class MultiMuxParameterClient:
    """Treat every arm's mux as one logical control source.

    A one-entry mapping is byte-equivalent to talking to that mux directly,
    which is what keeps fr3_droid unchanged.
    """

    def __init__(self, clients: dict[str, MuxParameterClient]) -> None:
        """Store the per-arm clients in registry (declaration) order."""
        if not clients:
            raise RuntimeError("MultiMuxParameterClient requires at least one arm mux client")
        self._clients = clients

    def get_active_source(self) -> str:
        """Return the source every arm agrees on, or ``MIXED_SOURCE``."""
        sources = {name: client.get_active_source() for name, client in self._clients.items()}
        distinct = set(sources.values())
        if len(distinct) == 1:
            return distinct.pop()
        logger.warning("Arm muxes disagree on active_source: {}", sources)
        return MIXED_SOURCE

    def set_active_source(self, source: str) -> None:
        """Set ``source`` on every arm's mux; raise naming every arm that refused."""
        failures: list[str] = []
        sole_error: Exception | None = None
        for name, client in self._clients.items():
            try:
                client.set_active_source(source)
            except Exception as exc:
                if sole_error is None:
                    sole_error = exc
                failures.append(f"{name}: {exc}")
        if not failures:
            return
        if len(self._clients) == 1 and sole_error is not None:
            # Single-arm deployment (fr3_droid): the arm name adds nothing, so surface
            # the mux client's own error verbatim — the pre-refactor text.
            raise sole_error
        raise RuntimeError(f"Failed to select mux source {source!r} on {'; '.join(failures)}")


class ControlModeService:
    """Own mode transitions while treating the mux parameter as authoritative."""

    def __init__(
        self,
        mux: MuxParameterClient,
        teleop_service: TeleopService,
        inference_service: InferenceService | None,
        recording_state_machine: RecordingStateMachine,
        startup_reset: StartupResetState | None = None,
    ) -> None:
        """Initialize transition collaborators and the serialization lock.

        ``inference_service`` is ``None`` on a deployment that declares no policy
        stack (``embodiment.platform.inference: false``, e.g. fr3_mobile_duo): no
        ``InferenceService`` is ever constructed for such a deployment, and every
        inference-touching operation below tolerates the absence.

        ``startup_reset`` is the process-wide :class:`StartupResetState` the lifespan
        idle-reset writes to; while it is unconfirmed this service reports
        ``available=False`` (see :meth:`status`). It defaults to a private, already
        confirmed state so a service built outside the app (tests) is unaffected.
        """
        self._mux = mux
        self._teleop = teleop_service
        self._inference = inference_service
        self._recording = recording_state_machine
        self._startup_reset = startup_reset if startup_reset is not None else StartupResetState()
        self._transition_lock = threading.Lock()

        # Background-refreshed snapshot of the mux active_source. status() serves
        # from this cache so the request path (system poll, mode guards) never
        # blocks on a synchronous ROS round-trip.
        self._cache_lock = threading.Lock()
        self._cached_source: str | None = None
        self._cached_at: float = 0.0
        self._cache_error: str | None = None
        self._refresh_stop = threading.Event()
        self._refresh_thread: threading.Thread | None = None
        # Seed synchronously so status() is meaningful immediately, then keep the
        # snapshot fresh in the background.
        self._refresh_cache_once()
        self._start_refresher()

    def _start_refresher(self) -> None:
        """Launch the daemon thread that keeps the status cache fresh."""
        if self._refresh_thread is not None:
            return
        self._refresh_thread = threading.Thread(
            target=self._refresh_loop, daemon=True, name="control_mode_status_refresh"
        )
        self._refresh_thread.start()

    def _refresh_loop(self) -> None:
        while not self._refresh_stop.wait(MUX_STATUS_REFRESH_INTERVAL_S):
            self._refresh_cache_once()

    def _refresh_cache_once(self) -> None:
        """Poll the mux once and update the cached snapshot (best-effort)."""
        try:
            source = self._mux.get_active_source()
        except Exception as exc:
            with self._cache_lock:
                self._cache_error = f"Control source mux unavailable: {exc}"
            return
        self._update_cache(source)

    def _update_cache(self, source: str) -> None:
        """Record an authoritative source we just observed or applied."""
        with self._cache_lock:
            self._cached_source = source
            self._cached_at = time.monotonic()
            self._cache_error = None

    def shutdown(self) -> None:
        """Stop the background status refresher (idempotent, clean shutdown hook)."""
        self._refresh_stop.set()
        thread = self._refresh_thread
        if thread is not None and thread.is_alive():
            with contextlib.suppress(Exception):
                thread.join(timeout=2.0)
        self._refresh_thread = None

    def _set_source(self, source: str) -> None:
        """Write ``source`` to every mux; a successful ``idle`` confirms the reset.

        A landed ``idle`` write is the proof that this process can drive the mux, so
        it clears a sticky unconfirmed startup reset (see :class:`StartupResetState`).
        """
        self._mux.set_active_source(source)
        if source == "idle":
            self._startup_reset.mark_confirmed()

    def status(self) -> ControlModeResponse:
        """Return the cached mux mode, failing closed when stale or unknown.

        Never issues a synchronous ROS call: the value is served from the
        background-refreshed snapshot so the polled request path stays fast.
        """
        response = self._cached_status()
        reason = self._startup_reset.unconfirmed_reason
        if reason is None:
            return response
        # The cached source may look perfectly healthy and still be an armed source
        # this backend inherited from before its restart. Report it (so the operator
        # sees what the mux is actually routing) but never as available.
        return ControlModeResponse(
            mode=response.mode,
            mux_source=response.mux_source,
            available=False,
            message=(
                f"Startup idle reset unconfirmed ({reason}); "
                "this backend has not proven it can drive the control source mux. "
                "Select IDLE to reset it."
            ),
        )

    def _cached_status(self) -> ControlModeResponse:
        """Map the cached snapshot to a response, failing closed when stale/unknown."""
        with self._cache_lock:
            source = self._cached_source
            cached_at = self._cached_at
            error = self._cache_error
        if source is None:
            return ControlModeResponse(
                mode=ControlMode.IDLE,
                mux_source="unknown",
                available=False,
                message=error or "Control source mux status not yet available",
            )
        age = time.monotonic() - cached_at
        if age > MUX_STATUS_STALE_S:
            detail = f" ({error})" if error else ""
            return ControlModeResponse(
                mode=SOURCE_TO_MODE.get(source, ControlMode.IDLE),
                mux_source=source,
                available=False,
                message=f"Control source mux status is stale ({age:.1f}s old); mux may be unavailable{detail}",
            )
        mode = SOURCE_TO_MODE.get(source)
        if mode is None:
            return ControlModeResponse(
                mode=ControlMode.IDLE,
                mux_source=source,
                available=False,
                message=f"Unknown mux active_source {source!r}; treating mode as IDLE",
            )
        return ControlModeResponse(mode=mode, mux_source=source)

    def require_mode(self, required: ControlMode, operation: str) -> None:
        """Raise a 409-mappable conflict unless the mux is in ``required`` mode."""
        with self._transition_lock:
            self._require_mode_unlocked(required, operation)

    def run_guarded(self, required: ControlMode, operation: str, action: Callable[[], T]) -> T:
        """Run an operation under the same lock used for mode transitions."""
        with self._transition_lock:
            self._require_mode_unlocked(required, operation)
            return action()

    def run_serialized(self, action: Callable[[], T]) -> T:
        """Run mode-independent cleanup without racing a mode transition."""
        with self._transition_lock:
            return action()

    def _require_mode_unlocked(self, required: ControlMode, operation: str) -> None:
        """Check a mode while the caller owns the transition lock."""
        status = self.status()
        if not status.available:
            raise ControlModeConflict(f"{operation} blocked: {status.message}")
        if status.mode != required:
            raise ControlModeConflict(
                f"{operation} requires {required.value} mode; current mode is {status.mode.value}"
            )

    def set_mode(self, target: ControlMode) -> ControlModeResponse:
        """Serialize and execute a safe transition to ``target``."""
        with self._transition_lock:
            recording_state = str(getattr(self._recording.current_state, "name", "UNKNOWN"))
            if recording_state in {"RECORDING", "REVIEWING"}:
                raise ControlModeConflict(
                    f"Cannot change control mode while recording state is {recording_state}"
                )
            if target == ControlMode.INFERENCE and self._inference is None:
                raise ControlModeConflict("Inference is not available on this deployment")

            current = self.status()
            if not current.available:
                self._rollback_idle()
                current = self.status()
            # Only short-circuit when the mux already reads the target AND there is
            # nothing left to tear down. A mux node restart defaults the source back
            # to idle while teleop/inference nodes keep running; short-circuiting on
            # mux state alone would leak those de-routed nodes (and a later
            # set_mode(TELEOP) could double-start teleop), so for an IDLE target we
            # also reconcile against actual activity.
            if current.mode == target and current.available and not (
                target == ControlMode.IDLE and self._anything_active()
            ):
                return current

            try:
                # Revoke hardware ownership before any potentially blocking
                # controller or policy teardown.
                self._set_source("idle")
                if target == ControlMode.IDLE:
                    self._stop_teleop_if_needed()
                    self._stop_inference_if_present()
                elif target == ControlMode.INFERENCE:
                    self._stop_teleop_if_needed()
                    self._stop_inference_if_present()
                    self._set_source("policy")
                else:
                    self._stop_inference_if_present()
                    self._set_source("vr")
            except Exception as exc:
                self._rollback_idle()
                raise RuntimeError(
                    f"Failed to transition control mode from {current.mode.value} to {target.value}: {exc}"
                ) from exc

            # Fail-closed confirmation: read the mux back authoritatively (a real
            # round-trip, not the cache) and refresh the cache so the polled
            # request path reflects the new mode immediately.
            result = self._read_and_cache()
            if not result.available or result.mode != target:
                self._rollback_idle()
                raise RuntimeError(
                    f"Control source mux did not confirm {target.value}; reported {result.mux_source!r}"
                )
            return result

    def _read_and_cache(self) -> ControlModeResponse:
        """Synchronously read the mux, refresh the cache, and return status()."""
        self._refresh_cache_once()
        return self.status()

    def _stop_inference_if_present(self) -> None:
        """Stop inference, unless this deployment never constructed an InferenceService."""
        if self._inference is not None:
            self._inference.stop_inference()

    def _anything_active(self) -> bool:
        """Best-effort check for teleop/inference activity, independent of the mux.

        Used to decide whether an IDLE transition may short-circuit: a mux node
        restart can leave the source at idle while our nodes keep running.
        """
        teleop_active = False
        with contextlib.suppress(Exception):
            teleop_active = self._teleop.get_teleop_status().is_active
        inference_active = False
        if self._inference is not None:
            with contextlib.suppress(Exception):
                inference_active = self._inference.is_active()
        return bool(teleop_active or inference_active)

    def _stop_teleop_if_needed(self) -> None:
        if self._teleop.get_teleop_status().is_active:
            self._teleop.stop_teleop()
        else:
            self._teleop.shutdown()

    def _rollback_idle(self) -> None:
        try:
            self._set_source("idle")
            self._update_cache("idle")
        except Exception as exc:
            logger.exception("Failed to roll control source mux back to IDLE")
            # The rollback is the last thing standing between a failed transition and
            # an arm left routed to a source nobody owns. Drop the cached snapshot so
            # status() is unavailable immediately, instead of continuing to serve the
            # last-known-good value for up to MUX_STATUS_STALE_S.
            with self._cache_lock:
                self._cached_source = None
                self._cached_at = 0.0
                self._cache_error = f"Control source mux rollback to IDLE failed: {exc}"
