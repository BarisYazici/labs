import pytest

from models.control_mode import ControlMode
from services.control_mode import MIXED_SOURCE, ControlModeService, MultiMuxParameterClient

# Sibling test modules are imported by bare name (pytest puts tests/ on sys.path).
from test_control_mode_service import FakeMux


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
    from unittest.mock import MagicMock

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
