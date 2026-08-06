import threading
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from models.control_mode import ControlMode
from services.control_mode import ControlModeConflict, ControlModeService


class FakeMux:
    def __init__(self, source: str = "idle", fail_on: str | None = None) -> None:
        self.source = source
        self.fail_on = fail_on
        self.events: list[str] = []
        self.get_calls = 0

    def get_active_source(self) -> str:
        self.get_calls += 1
        return self.source

    def set_active_source(self, source: str) -> None:
        self.events.append(f"mux:{source}")
        if source == self.fail_on:
            raise RuntimeError("injected mux failure")
        self.source = source


def make_service(
    source: str = "idle",
    recording_state: str = "IDLE",
    fail_on: str | None = None,
    inference_enabled: bool = True,
) -> tuple[ControlModeService, FakeMux, MagicMock, MagicMock | None]:
    events: list[str] = []
    mux = FakeMux(source, fail_on)
    mux.events = events
    teleop = MagicMock()
    teleop.get_teleop_status.return_value = SimpleNamespace(is_active=source == "vr")
    teleop.stop_teleop.side_effect = lambda: events.append("teleop:stop")
    teleop.shutdown.side_effect = lambda: events.append("teleop:shutdown")
    inference: MagicMock | None = None
    if inference_enabled:
        inference = MagicMock()
        inference.stop_inference.side_effect = lambda: events.append("policy:stop")
    recording = MagicMock()
    recording.current_state.name = recording_state
    return ControlModeService(mux, teleop, inference, recording), mux, teleop, inference


def test_teleop_to_inference_transition_order() -> None:
    service, mux, _, _ = make_service("vr")

    result = service.set_mode(ControlMode.INFERENCE)

    assert result.mode == ControlMode.INFERENCE
    assert mux.events == ["mux:idle", "teleop:stop", "policy:stop", "mux:policy"]


def test_idle_transition_reconciles_when_mux_idle_but_nodes_active() -> None:
    # A mux node restart can leave the source at idle while teleop is still
    # running. set_mode(IDLE) must NOT short-circuit on mux state alone; it must
    # tear the running nodes down.
    service, mux, teleop, inference = make_service("idle")
    service.shutdown()
    teleop.get_teleop_status.return_value = SimpleNamespace(is_active=True)
    inference.is_active.return_value = False
    mux.events.clear()

    result = service.set_mode(ControlMode.IDLE)

    assert result.mode == ControlMode.IDLE
    assert "teleop:stop" in mux.events  # teardown ran despite mux already idle


def test_idle_transition_short_circuits_when_idle_and_inactive() -> None:
    service, mux, teleop, inference = make_service("idle")
    service.shutdown()
    teleop.get_teleop_status.return_value = SimpleNamespace(is_active=False)
    inference.is_active.return_value = False
    mux.events.clear()

    result = service.set_mode(ControlMode.IDLE)

    assert result.mode == ControlMode.IDLE
    assert mux.events == []  # nothing active -> no teardown, no writes


# The startup fail-closed reset used to live here as
# ControlModeService.initialize_fail_closed(), which no production code path ever
# called (the lifespan drives the mux client directly). It was deleted rather than
# left as a second, untested-in-production way to force idle; the one live path,
# dependencies.reset_control_mux_to_idle, is covered in test_control_mux_startup_reset.py.


def test_inference_to_teleop_transition_order() -> None:
    service, mux, _, _ = make_service("policy")

    result = service.set_mode(ControlMode.TELEOP)

    assert result.mode == ControlMode.TELEOP
    assert mux.events == ["mux:idle", "policy:stop", "mux:vr"]


def test_transition_failure_rolls_mux_back_to_idle() -> None:
    service, mux, _, _ = make_service("vr", fail_on="policy")

    with pytest.raises(RuntimeError, match="Failed to transition"):
        service.set_mode(ControlMode.INFERENCE)

    assert mux.source == "idle"
    assert mux.events[-1] == "mux:idle"


@pytest.mark.parametrize("recording_state", ["RECORDING", "REVIEWING"])
def test_transition_rejected_while_recording_or_reviewing(recording_state: str) -> None:
    service, mux, _, _ = make_service("idle", recording_state=recording_state)

    with pytest.raises(ControlModeConflict, match=recording_state):
        service.set_mode(ControlMode.TELEOP)

    assert mux.events == []


def test_status_is_seeded_from_mux_and_fails_closed_on_unknown_source() -> None:
    service, mux, _, _ = make_service("policy")
    service.shutdown()  # stop the background refresher for deterministic assertions
    assert service.status().mode == ControlMode.INFERENCE

    # An unknown source is only reflected after a refresh (status() reads cache).
    mux.source = "unexpected"
    service._refresh_cache_once()
    status = service.status()
    assert status.mode == ControlMode.IDLE
    assert status.available is False


def test_status_serves_cache_without_synchronous_mux_read() -> None:
    service, mux, _, _ = make_service("policy")
    service.shutdown()  # stop the background refresher so get_calls is stable
    calls_after_seed = mux.get_calls

    # The mux moves underneath us, but status() must not read it synchronously.
    mux.source = "vr"
    for _ in range(5):
        assert service.status().mode == ControlMode.INFERENCE
    assert mux.get_calls == calls_after_seed


def test_status_reports_unavailable_when_cache_is_stale() -> None:
    service, _, _, _ = make_service("policy")
    service.shutdown()
    # Force the cached snapshot to look old without waiting real time.
    service._cached_at = time.monotonic() - (3.0 + 5.0)

    status = service.status()
    assert status.available is False
    assert "stale" in (status.message or "")


def test_set_mode_updates_cache_directly_on_success() -> None:
    service, mux, _, _ = make_service("idle")
    service.shutdown()  # ensure only set_mode's own read-back touches the cache

    result = service.set_mode(ControlMode.INFERENCE)

    assert result.mode == ControlMode.INFERENCE
    # Cached status now reflects the new mode with no further synchronous read.
    calls = mux.get_calls
    assert service.status().mode == ControlMode.INFERENCE
    assert mux.get_calls == calls


def test_set_mode_inference_is_rejected_with_a_clear_error_when_inference_is_none() -> None:
    """I3: a deployment with no policy stack must reject INFERENCE, not crash.

    ``inference_service=None`` mirrors what ``get_inference_service_if_enabled``
    hands ControlModeService when ``embodiment.platform.inference`` is False
    (fr3_mobile_duo). set_mode(INFERENCE) must never touch the mux in that case.
    """
    service, mux, _, _ = make_service("idle", inference_enabled=False)
    service.shutdown()

    with pytest.raises(ControlModeConflict, match="Inference is not available"):
        service.set_mode(ControlMode.INFERENCE)

    assert mux.events == []  # rejected before any mux I/O


def test_idle_and_teleop_transitions_tolerate_no_inference_service() -> None:
    """I3: IDLE/TELEOP transitions must not crash when inference_service is None
    (they used to unconditionally call self._inference.stop_inference())."""
    service, mux, teleop, _ = make_service("vr", inference_enabled=False)
    service.shutdown()

    result = service.set_mode(ControlMode.IDLE)

    assert result.mode == ControlMode.IDLE
    # mux.events is the shared event log (mux + teleop both append to it); no
    # "policy:stop" appears since there is no InferenceService to call.
    assert mux.events == ["mux:idle", "teleop:stop"]
    teleop.stop_teleop.assert_called_once()


def test_concurrent_transitions_are_serialized() -> None:
    service, mux, _, _ = make_service("idle")
    original_set = mux.set_active_source

    def slow_set(source: str) -> None:
        time.sleep(0.01)
        original_set(source)

    mux.set_active_source = slow_set  # type: ignore[method-assign]
    threads = [
        threading.Thread(target=service.set_mode, args=(ControlMode.INFERENCE,)),
        threading.Thread(target=service.set_mode, args=(ControlMode.TELEOP,)),
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()

    # Each transition's writes remain contiguous; without the service lock the
    # two idle handoffs can interleave before either final source selection.
    writes = [event for event in mux.events if event.startswith("mux:")]
    assert writes in (
        ["mux:idle", "mux:policy", "mux:idle", "mux:vr"],
        ["mux:idle", "mux:vr", "mux:idle", "mux:policy"],
    )
