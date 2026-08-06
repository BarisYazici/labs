from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from models.control_mode import ControlMode
from services.control_mode import (
    MIXED_SOURCE,
    ControlModeService,
    MultiMuxParameterClient,
    RosMuxParameterClient,
)

# Sibling test modules are imported by bare name (pytest puts tests/ on sys.path).
from test_control_mode_service import FakeMux


class RefusingMux(FakeMux):
    """FakeMux that refuses several sources, including the rollback's ``idle``."""

    def __init__(self, source: str = "idle", refuse: tuple[str, ...] = ()) -> None:
        super().__init__(source)
        self.refuse = set(refuse)

    def set_active_source(self, source: str) -> None:
        self.events.append(f"mux:{source}")
        if source in self.refuse:
            raise RuntimeError("injected mux failure")
        self.source = source


def make_multi_arm_service(mux: MultiMuxParameterClient) -> ControlModeService:
    """Build a service over a multi-arm mux with the background refresher stopped."""
    teleop = MagicMock()
    teleop.get_teleop_status.return_value = SimpleNamespace(is_active=False)
    recording = MagicMock()
    recording.current_state.name = "IDLE"
    service = ControlModeService(mux, teleop, MagicMock(), recording)
    service.shutdown()  # no background refresh racing the assertions
    return service


def test_single_client_behaves_exactly_like_the_bare_client():
    inner = FakeMux("vr")
    multi = MultiMuxParameterClient({"fr3": inner})
    assert multi.get_active_source() == "vr"
    multi.set_active_source("idle")
    assert inner.source == "idle"
    assert inner.events == ["mux:idle"]


def test_set_fans_out_to_every_arm_in_registry_order():
    left, right = FakeMux("idle"), FakeMux("idle")
    multi = MultiMuxParameterClient({"left": left, "right": right})
    multi.set_active_source("vr")
    assert (left.source, right.source) == ("vr", "vr")


def test_get_returns_mixed_when_arms_disagree():
    multi = MultiMuxParameterClient({"left": FakeMux("vr"), "right": FakeMux("idle")})
    assert multi.get_active_source() == MIXED_SOURCE


def test_set_names_the_failing_arm_and_still_attempts_the_others():
    left, right = FakeMux("idle", fail_on="vr"), FakeMux("idle")
    multi = MultiMuxParameterClient({"left": left, "right": right})
    with pytest.raises(RuntimeError, match="left"):
        multi.set_active_source("vr")
    assert right.source == "vr"  # the healthy arm was still driven


def test_control_mode_status_is_unavailable_while_arms_disagree():
    multi = MultiMuxParameterClient({"left": FakeMux("vr"), "right": FakeMux("idle")})
    recording = MagicMock()
    recording.current_state.name = "IDLE"
    service = ControlModeService(multi, MagicMock(), MagicMock(), recording)
    service.shutdown()
    status = service.status()
    assert status.mux_source == MIXED_SOURCE
    assert status.available is False
    assert status.mode == ControlMode.IDLE  # fail closed while the arms disagree


def test_mux_node_constant_is_gone():
    import services.control_mode as module

    assert not hasattr(module, "MUX_NODE")


# --- single-arm (fr3_droid) error text ---------------------------------------------


def test_single_arm_failure_surfaces_the_mux_error_verbatim():
    """One arm means the arm name adds nothing; fr3_droid sees the unwrapped error."""

    class Boom:
        def get_active_source(self) -> str:
            return "idle"

        def set_active_source(self, source: str) -> None:
            raise RuntimeError(f"Failed to select mux source {source!r}: mux rejected active_source")

    multi = MultiMuxParameterClient({"fr3": Boom()})
    with pytest.raises(RuntimeError) as excinfo:
        multi.set_active_source("vr")
    assert str(excinfo.value) == "Failed to select mux source 'vr': mux rejected active_source"


def test_ros_client_set_failure_message_matches_the_pre_refactor_format():
    """Exact-match the message shape from a8b65a6 (pre-refactor control_mode.py)."""

    class FakeFuture:
        def __init__(self, result: object) -> None:
            self._result = result

        def add_done_callback(self, callback):
            callback(self)

        def done(self) -> bool:
            return True

        def result(self) -> object:
            return self._result

    class FakeRosClient:
        srv_name = "/fr3/control_source_mux/set_parameters_atomically"

        def __init__(self, response: object) -> None:
            self._response = response

        def wait_for_service(self, timeout_sec: float | None = None) -> bool:
            return True

        def call_async(self, request: object) -> FakeFuture:
            return FakeFuture(self._response)

    response = SimpleNamespace(
        result=SimpleNamespace(successful=False, reason="mux rejected active_source (VR engaged)")
    )
    node = SimpleNamespace(create_client=lambda srv_type, name: FakeRosClient(response))
    client = RosMuxParameterClient(SimpleNamespace(node=node), "/fr3/control_source_mux")

    with pytest.raises(RuntimeError) as excinfo:
        client.set_active_source("vr")

    assert str(excinfo.value) == (
        "Failed to select mux source 'vr': mux rejected active_source (VR engaged)"
    )


# --- multi-arm rollback -------------------------------------------------------------


def test_failed_transition_rolls_every_arm_back_to_idle():
    left, right = FakeMux("idle"), FakeMux("idle", fail_on="vr")
    service = make_multi_arm_service(MultiMuxParameterClient({"left": left, "right": right}))

    with pytest.raises(RuntimeError, match="right"):
        service.set_mode(ControlMode.TELEOP)

    # Both arms show the vr attempt and then the rollback — the arm that accepted vr
    # must not be left routed to a source the transition never completed.
    assert left.events == ["mux:idle", "mux:vr", "mux:idle"]
    assert right.events == ["mux:idle", "mux:vr", "mux:idle"]
    assert (left.source, right.source) == ("idle", "idle")


def test_failed_rollback_invalidates_the_cache_immediately():
    left = FakeMux("idle")
    right = RefusingMux("idle", refuse=("vr", "idle"))  # also refuses the rollback
    service = make_multi_arm_service(MultiMuxParameterClient({"left": left, "right": right}))

    with pytest.raises(RuntimeError, match="right"):
        service.set_mode(ControlMode.TELEOP)

    status = service.status()
    # Not "idle": the rollback failed, so the cache must not claim a known-good source
    # for the next MUX_STATUS_STALE_S seconds.
    assert status.mux_source == "unknown"
    assert status.available is False
    assert status.message is not None
    assert "rollback to IDLE failed" in status.message
