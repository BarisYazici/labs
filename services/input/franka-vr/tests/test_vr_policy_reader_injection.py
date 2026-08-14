"""VRPolicy must accept an injected OculusReader so one adb stream serves both arms.

Pure `ast` inspection: importing VRPolicy would start a reader thread and shell out
to adb, which is exactly what this contract exists to avoid doing twice.
"""
import ast
from pathlib import Path

_SRC = (
    Path(__file__).parents[1]
    / "src" / "third_party" / "droid" / "droid" / "controllers" / "oculus_controller.py"
)


def _init_node():
    tree = ast.parse(_SRC.read_text())
    cls = next(n for n in ast.walk(tree) if isinstance(n, ast.ClassDef) and n.name == "VRPolicy")
    return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "__init__")


def test_init_accepts_an_injected_reader_defaulting_to_none():
    init = _init_node()
    names = [a.arg for a in init.args.args]
    assert "oculus_reader" in names
    # ...and it defaults to None, so every existing caller is unaffected.
    offset = len(names) - len(init.args.defaults)
    default = init.args.defaults[names.index("oculus_reader") - offset]
    assert isinstance(default, ast.Constant) and default.value is None


def test_right_controller_is_still_the_first_positional_argument():
    init = _init_node()
    assert [a.arg for a in init.args.args][:2] == ["self", "right_controller"]


def test_init_accepts_spatial_rotation_defaulting_to_stock_behaviour():
    """The rotation-reference flag must be opt-in, so fr3_droid's feel is untouched."""
    init = _init_node()
    names = [a.arg for a in init.args.args]
    assert "spatial_rotation" in names
    offset = len(names) - len(init.args.defaults)
    default = init.args.defaults[names.index("spatial_rotation") - offset]
    assert isinstance(default, ast.Constant) and default.value is False


def test_an_injected_reader_short_circuits_reader_construction():
    src = _SRC.read_text()
    assert "if oculus_reader is not None:" in src
    assert "self.oculus_reader = oculus_reader" in src
