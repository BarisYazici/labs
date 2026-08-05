"""Both controller-manager and controller-state topics must be overridable."""
from pathlib import Path

_LAUNCH = (
    Path(__file__).parents[1]
    / "src" / "controller_coordinator" / "launch" / "controller_coordinator.launch.py"
)
_CPP = (
    Path(__file__).parents[1]
    / "src" / "controller_coordinator" / "src" / "controller_coordinator.cpp"
)


def test_launch_lets_the_config_override_the_controller_manager_namespace():
    """Whitespace-normalised: the implementation wraps both calls across lines."""
    src = " ".join(_LAUNCH.read_text().split())
    assert 'config.get( "controller_manager_namespace", f"{coordinator_namespace}/controller_manager", )' in src
    assert 'config.get("controller_state_topic", "")' in src


def test_node_declares_controller_state_topic_defaulting_to_empty():
    src = _CPP.read_text()
    assert 'declare_parameter("controller_state_topic", "")' in src


def test_empty_controller_state_topic_falls_back_to_the_namespace_derivation():
    src = _CPP.read_text()
    assert "controller_state_topic.empty()" in src
    assert 'operating_controller_name_ + "/state"' in src
