import ast
from pathlib import Path


MODULE = (
    Path(__file__).parents[1]
    / "src"
    / "franka_policy"
    / "policy_inference_node.py"
)


def test_policy_joint_and_gripper_use_mux_source_topics():
    tree = ast.parse(MODULE.read_text())
    literals = {
        node.value
        for node in ast.walk(tree)
        if isinstance(node, ast.Constant) and isinstance(node.value, str)
    }
    assert "/fr3/source/policy/joint_states" in literals
    assert (
        "/fr3/source/policy/gripper/gripper_client/"
        "target_gripper_width_percent"
    ) in literals
    assert "/follower/vr/joint_states" not in literals
    assert (
        "/follower/gripper/gripper_client/"
        "target_gripper_width_percent"
    ) not in literals
