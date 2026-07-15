import numpy as np
import pytest

def test_public_api_imports():
    from franka_ik import (MujocoIKSolver, QPIKSolver, TeleopMapper,
                           pose_to_xyz_euler, normalize_euler)
    assert issubclass(QPIKSolver, MujocoIKSolver)

def test_solver_loads_fr3_from_package_assets():
    pytest.importorskip("mujoco")
    from franka_ik import QPIKSolver
    ik = QPIKSolver()
    assert "franka_ik" in ik._model_path and ik._model_path.endswith("fr3.xml")
