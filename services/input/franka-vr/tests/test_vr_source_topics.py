"""The fr3_droid single-arm topic contract, pinned against the config builder.

Previously this file grepped vr_teleop_node.py for f-string literals. The node is
now config-driven, so the contract lives in franka_vr.arm_pipeline.legacy_arm_config
-- which is what runs when `arms` is unset, i.e. exactly the fr3_droid case.
"""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from franka_vr.arm_pipeline import legacy_arm_config  # noqa: E402

_NODE = Path(__file__).parents[1] / "src" / "franka_vr" / "vr_teleop_node.py"


def _fr3_droid():
    """Exactly deployments/fr3_droid/config_vr.yml."""
    return legacy_arm_config(
        namespace="fr3",
        arm_source_topic="/fr3/source/vr/joint_states",
        engaged_topic="/fr3/source/vr/engaged",
        stock_mapping=False,
        gripper_invert=True,
    )


def test_source_topics_are_the_ones_the_mux_subscribes_to():
    cfg = _fr3_droid()
    assert cfg.source_topic == "/fr3/source/vr/joint_states"
    assert cfg.engaged_topic == "/fr3/source/vr/engaged"


def test_the_node_never_publishes_the_hardware_follower_target():
    """Only control-source-mux may publish follower targets (ARCHITECTURE.md section 4.2)."""
    cfg = _fr3_droid()
    for topic in (cfg.source_topic, cfg.action_topic, cfg.cartesian_topic, cfg.gripper_topic):
        assert "/follower/" not in topic
    assert "/follower/vr/joint_states" not in _NODE.read_text()


def test_leader_topics_match_what_the_bridge_and_recorder_expect():
    cfg = _fr3_droid()
    assert cfg.action_topic == "/fr3/leader/vr/joint_velocity"
    assert cfg.gripper_topic.startswith("/fr3/leader/gripper/gripper_client/")


def test_arms_parameter_defaults_to_the_legacy_single_arm_path():
    """Whitespace-normalised: the node wraps this declaration across three lines."""
    source = " ".join(_NODE.read_text().split())
    assert 'self.declare_parameter( "arms", [""],' in source
    assert "legacy_arm_config(" in source
