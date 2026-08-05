"""The mux launch file must accept a namespace so two instances can coexist."""
import ast
from pathlib import Path

_LAUNCH = (
    Path(__file__).parents[1]
    / "src" / "control_source_mux" / "launch" / "main.launch.py"
)


def test_namespace_is_a_launch_argument_defaulting_to_fr3():
    tree = ast.parse(_LAUNCH.read_text())
    defaults = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, "id", "") == "DeclareLaunchArgument":
            name = node.args[0].value
            for kw in node.keywords:
                if kw.arg == "default_value" and isinstance(kw.value, ast.Constant):
                    defaults[name] = kw.value.value
    assert defaults.get("namespace") == "/fr3"


def test_the_node_namespace_is_not_hardcoded():
    src = _LAUNCH.read_text()
    assert 'namespace="/fr3"' not in src
    assert 'namespace=LaunchConfiguration("namespace")' in src
