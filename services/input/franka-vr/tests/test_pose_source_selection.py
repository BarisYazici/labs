import ast
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

NODE = Path(__file__).parents[1] / "src" / "franka_vr" / "vr_teleop_node.py"


def _factory_source():
    tree = ast.parse(NODE.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == "_make_oculus_reader":
            return ast.get_source_segment(NODE.read_text(encoding="utf-8"), node)
    raise AssertionError("_make_oculus_reader not found")


def test_factory_delegates_to_select_pose_source():
    source = _factory_source()
    assert "select_pose_source" in source


def test_factory_builds_a_webxr_source_and_starts_its_server():
    source = _factory_source()
    assert "WebXRPoseSource" in source
    assert "start_pose_server" in source


def test_factory_reads_the_documented_environment_variables():
    source = _factory_source()
    for name in ("VR_DRY_RUN", "VR_POSE_PORT", "VR_POSE_MAX_AGE_S"):
        assert name in source, f"{name} not honoured by _make_oculus_reader"


def test_proximity_disable_is_not_called_for_the_webxr_path():
    """The browser has no proximity automation; calling adb for it would be noise."""
    full = NODE.read_text(encoding="utf-8")
    tree = ast.parse(full)
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == "_make_oculus_reader":
            assert "disable_quest_proximity" not in ast.get_source_segment(full, node)
            return
    raise AssertionError("_make_oculus_reader not found")