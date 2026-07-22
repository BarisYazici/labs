"""Idle-CPU regression: the VR node must cap the OpenBLAS/OMP thread pools.

Root cause (profiled 2026-07-21): numpy/scipy link OpenBLAS, whose worker pool
busy-spins between calls. _on_state runs small-matrix scipy/LAPACK math at
~1 kHz (pose_to_xyz_euler -> Rotation.from_quat/as_euler), so the pool never
idles and its native threads burn ~285% CPU whether or not teleop is engaged
(reproduced: unset -> 269% across 3 hot threads; NUM_THREADS=1 -> 26%, none
hot). For this node's tiny (<=7 DOF / 4x4) matrices single-threaded BLAS is
equal-or-faster, so the cap is pure win with identical numerics.

These tests pin the two load-bearing properties of the fix without importing
rclpy (pure ``ast``, like test_vr_source_topics.py), so they run in the host
suite:
  1. the thread-cap env defaults are set (OPENBLAS_NUM_THREADS and OMP_NUM_THREADS
     at minimum);
  2. they are set BEFORE ``import numpy`` -- otherwise OpenBLAS has already read
     its (uncapped) thread count and the cap is a no-op.
"""

import ast
from pathlib import Path


MODULE = (
    Path(__file__).parents[1]
    / "src"
    / "franka_vr"
    / "vr_teleop_node.py"
)


def _capped_env_names(tree):
    """Names X for which `os.environ.setdefault("X", ...)` appears at module
    top level (covers the literal loop body form too)."""
    names = set()
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute)
            and node.func.attr == "setdefault"
            and isinstance(node.func.value, ast.Attribute)
            and node.func.value.attr == "environ"
            and node.args
            and isinstance(node.args[0], ast.Constant)
        ):
            names.add(node.args[0].value)
    # Also collect any string constants that sit inside the setdefault loop
    # iterable (`for _e in (... ): os.environ.setdefault(_e, "1")`).
    for node in ast.walk(tree):
        if isinstance(node, ast.For) and any(
            isinstance(c, ast.Call)
            and isinstance(c.func, ast.Attribute)
            and c.func.attr == "setdefault"
            for c in ast.walk(node)
        ):
            for elt in ast.walk(node.iter):
                if isinstance(elt, ast.Constant) and isinstance(elt.value, str):
                    names.add(elt.value)
    return names


def _first_lineno_setting_blas(tree):
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute)
            and node.func.attr == "setdefault"
            and isinstance(node.func.value, ast.Attribute)
            and node.func.value.attr == "environ"
        ):
            return node.lineno
    return None


def _numpy_import_lineno(tree):
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name == "numpy":
                    return node.lineno
    return None


def test_blas_thread_pools_are_capped():
    tree = ast.parse(MODULE.read_text())
    names = _capped_env_names(tree)
    assert "OPENBLAS_NUM_THREADS" in names, names
    assert "OMP_NUM_THREADS" in names, names


def test_cap_is_set_before_numpy_import():
    tree = ast.parse(MODULE.read_text())
    cap_line = _first_lineno_setting_blas(tree)
    numpy_line = _numpy_import_lineno(tree)
    assert cap_line is not None, "no os.environ.setdefault thread cap found"
    assert numpy_line is not None, "numpy import not found"
    # The cap must execute before numpy (and thus OpenBLAS) is imported, or it
    # is read too late and does nothing.
    assert cap_line < numpy_line, (
        f"thread cap at line {cap_line} must precede numpy import at "
        f"line {numpy_line}"
    )
