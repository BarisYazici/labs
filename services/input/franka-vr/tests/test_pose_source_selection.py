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


def test_factory_validates_the_port_and_the_staleness_cutoff():
    """A malformed value must fail by name, and the cutoff must stay inside its band."""
    source = _factory_source()
    assert "resolve_max_pose_age_s" in source
    assert "resolve_pose_port" in source


def test_factory_threads_a_logger_into_the_source_and_the_server():
    """Without this the WebXR path is silent, including a bind failure on its thread."""
    source = _factory_source()
    assert "def _make_oculus_reader(logger=None):" in source
    assert "logger=logger" in source
    assert "start_pose_server(source, port=port, logger=logger)" in source


def test_the_node_hands_its_ros_logger_to_the_factory():
    full = NODE.read_text(encoding="utf-8")
    assert "_make_oculus_reader(self.get_logger())" in full


def test_the_proximity_broadcast_is_guarded_on_the_apk_reader_type():
    """Positive check, so a future third source type does not inherit adb broadcasts."""
    full = NODE.read_text(encoding="utf-8")
    assert "isinstance(self._reader, OculusReader)" in full


def test_dry_run_logs_the_mapped_robot_frame_position():
    """The dry run is the only check on hand-axis-to-robot-axis, so it must log it."""
    full = NODE.read_text(encoding="utf-8")
    assert "global_to_env_mat" in full, "the mapped position must use VRPolicy's own remap"
    assert "_log_dry_run" in full


def test_proximity_disable_is_not_called_for_the_webxr_path():
    """The browser has no proximity automation; calling adb for it would be noise."""
    full = NODE.read_text(encoding="utf-8")
    tree = ast.parse(full)
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == "_make_oculus_reader":
            assert "disable_quest_proximity" not in ast.get_source_segment(full, node)
            return
    raise AssertionError("_make_oculus_reader not found")