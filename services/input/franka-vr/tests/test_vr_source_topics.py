import ast
from pathlib import Path


MODULE = (
    Path(__file__).parents[1]
    / "src"
    / "franka_vr"
    / "vr_teleop_node.py"
)


def _string_literals():
    tree = ast.parse(MODULE.read_text())
    return {
        node.value
        for node in ast.walk(tree)
        if isinstance(node, ast.Constant) and isinstance(node.value, str)
    }


def test_vr_arm_and_engagement_use_mux_source_topics():
    literals = _string_literals()
    assert "/fr3/source/vr/joint_states" in literals
    assert "/fr3/source/vr/engaged" in literals
    assert "/follower/vr/joint_states" not in literals


def test_recording_topics_remain_leader_topics():
    source = MODULE.read_text()
    assert 'f"/{ns}/leader/vr/joint_velocity"' in source
    assert 'f"/{ns}/leader/gripper/gripper_client/' in source
    assert 'f"/{ns}/leader/vr/review_event"' in source
