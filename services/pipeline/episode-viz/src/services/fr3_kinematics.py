"""Forward kinematics for the FR3 arm, driving the Rerun 3D robot view.

The URDF + *visual* meshes are fetched at build time by
``scripts/fetch_urdf_assets.sh`` into ``$FR3_ASSETS_DIR`` (default ``assets/``);
they are intentionally absent from git history. This module parses that URDF
with a minimal ``xml.etree.ElementTree`` reader (no third-party URDF library,
so the prod image stays free of the ``trimesh``/``scipy``/``shapely`` mesh
stack, none of which is needed here) and computes per-frame link poses. No ROS,
no MuJoCo at runtime -- just the stdlib XML parser + ``numpy``.

Entity-path & transform convention (Task 4 depends on this)
-----------------------------------------------------------
* Entity paths are **FLAT**: every link ``fr3_linkN`` / ``fr3_hand`` /
  ``fr3_*finger`` maps to ``robot/<link_name>`` -- NOT a nested
  ``robot/fr3_link0/fr3_link1/...`` hierarchy.
* ``joint_transforms`` returns **WORLD-ABSOLUTE** poses (relative to the robot
  base ``fr3_link0``, which is the world root here) for every link, as
  ``(translation[3], rotmat 3x3)``.

Why flat + world-absolute: each link's pose is independent, so Task 4 logs a
``rr.Transform3D`` at a stable ``robot/<link>`` path every frame without
maintaining Rerun's parent/child transform hierarchy or a fixed log order. Mesh
placement then only needs the visual's own origin as a static child transform
under ``robot/<link>`` (carried by ``MeshRef.origin_xyz`` / ``origin_rpy``).

Hand-rolled FK (rerun-sdk ships no in-SDK URDF/FK class in 0.34; its URDF
support is an external data-loader executable) chains, root -> leaf:
    revolute: T = origin(xyz,rpy) @ Rot(axis, q_i)
    prismatic: T = origin(xyz,rpy) @ Trans(axis * displacement)
    fixed:    T = origin(xyz,rpy)
verified bit-identical to the in-repo MuJoCo FK oracle (see the FK tests).
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Sequence

import numpy as np

# Arm joint name -> index into the 7-vector q.
_ARM_JOINT_INDEX = {f"fr3_joint{k}": k - 1 for k in range(1, 8)}
# FR3 finger travel per side is 0 .. 0.04 m (gripper opens 0 .. 0.08 m).
_FINGER_MAX_TRAVEL = 0.04


@dataclass(frozen=True)
class MeshRef:
    """A single visual mesh and where to hang it in the Rerun entity tree.

    ``origin_xyz`` / ``origin_rpy`` are the visual's origin *relative to its
    link frame* (identity for the FR3 arm links); Task 4 applies them as a
    static child transform under ``entity_path``.
    """

    entity_path: str
    mesh_file: Path
    origin_xyz: np.ndarray  # shape (3,)
    origin_rpy: np.ndarray  # shape (3,)


# --- minimal URDF model (only what FK + mesh placement need) -----------------


@dataclass(frozen=True)
class _Visual:
    """A ``<visual>`` entry: its mesh filename + origin (URDF gives rpy directly)."""

    mesh_filename: str | None
    origin_xyz: np.ndarray  # shape (3,)
    origin_rpy: np.ndarray  # shape (3,)
    scale: np.ndarray | None  # shape (3,) or None when unspecified


@dataclass(frozen=True)
class _Link:
    name: str
    visuals: list[_Visual] = field(default_factory=list)


@dataclass(frozen=True)
class _Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: np.ndarray  # 4x4 parent-relative rest transform
    axis: np.ndarray  # shape (3,)


@dataclass(frozen=True)
class _Robot:
    links: list[_Link]
    joints: list[_Joint]


def _floats(text: str | None, default: Sequence[float]) -> np.ndarray:
    """Parse a whitespace-separated float triple, falling back to ``default``."""
    if text is None or not text.strip():
        return np.asarray(default, float)
    return np.asarray([float(v) for v in text.split()], float)


def _rpy_to_matrix(rpy: np.ndarray) -> np.ndarray:
    """URDF roll-pitch-yaw (extrinsic X-Y-Z) -> 3x3 rotation ``Rz @ Ry @ Rx``."""
    roll, pitch, yaw = (float(v) for v in rpy)
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _origin_matrix(elem: ET.Element | None) -> np.ndarray:
    """Build a 4x4 transform from an ``<origin>`` element (identity if absent)."""
    mat = np.eye(4)
    if elem is None:
        return mat
    origin = elem.find("origin")
    if origin is None:
        return mat
    xyz = _floats(origin.get("xyz"), (0.0, 0.0, 0.0))
    rpy = _floats(origin.get("rpy"), (0.0, 0.0, 0.0))
    mat[:3, :3] = _rpy_to_matrix(rpy)
    mat[:3, 3] = xyz
    return mat


def _parse_urdf(urdf_path: Path) -> _Robot:
    """Parse the FR3 URDF into the minimal link/joint model FK needs."""
    root = ET.parse(urdf_path).getroot()

    links: list[_Link] = []
    for link_el in root.findall("link"):
        name = link_el.get("name", "")
        visuals: list[_Visual] = []
        for vis_el in link_el.findall("visual"):
            origin = vis_el.find("origin")
            xyz = _floats(origin.get("xyz") if origin is not None else None, (0.0, 0.0, 0.0))
            rpy = _floats(origin.get("rpy") if origin is not None else None, (0.0, 0.0, 0.0))
            mesh_el = vis_el.find("geometry/mesh")
            mesh_filename = mesh_el.get("filename") if mesh_el is not None else None
            scale = None
            if mesh_el is not None and mesh_el.get("scale"):
                scale = _floats(mesh_el.get("scale"), (1.0, 1.0, 1.0))
            visuals.append(
                _Visual(
                    mesh_filename=mesh_filename,
                    origin_xyz=xyz,
                    origin_rpy=rpy,
                    scale=scale,
                )
            )
        links.append(_Link(name=name, visuals=visuals))

    joints: list[_Joint] = []
    for joint_el in root.findall("joint"):
        parent_el = joint_el.find("parent")
        child_el = joint_el.find("child")
        if parent_el is None or child_el is None:
            continue
        axis_el = joint_el.find("axis")
        # URDF default joint axis is +x when <axis> is omitted.
        axis = _floats(axis_el.get("xyz") if axis_el is not None else None, (1.0, 0.0, 0.0))
        joints.append(
            _Joint(
                name=joint_el.get("name", ""),
                type=joint_el.get("type", "fixed"),
                parent=parent_el.get("link", ""),
                child=child_el.get("link", ""),
                origin=_origin_matrix(joint_el),
                axis=axis,
            )
        )

    return _Robot(links=links, joints=joints)


def _axis_angle_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rodrigues rotation of ``angle`` rad about (normalized) ``axis``."""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    x, y, z = a
    c, s = np.cos(angle), np.sin(angle)
    cc = 1.0 - c
    return np.array(
        [
            [c + x * x * cc, x * y * cc - z * s, x * z * cc + y * s],
            [y * x * cc + z * s, c + y * y * cc, y * z * cc - x * s],
            [z * x * cc - y * s, z * y * cc + x * s, c + z * z * cc],
        ]
    )


class Fr3Kinematics:
    """FR3 forward kinematics over a fetched ``fr3.urdf``.

    Parameters
    ----------
    urdf_path:
        Path to the URDF produced by ``fetch_urdf_assets.sh`` (mesh filenames
        rewritten relative to the URDF's directory).
    """

    def __init__(self, urdf_path: Path):
        self.urdf_path = Path(urdf_path)
        self._mesh_root = self.urdf_path.parent
        # Parse the kinematic tree only -- meshes are never loaded (FK needs the
        # tree alone; mesh geometry is placed by Task 4 straight from the file).
        self._robot = _parse_urdf(self.urdf_path)

        # Kinematic tree: parent link -> child joints, plus the root link.
        self._children: dict[str, list[_Joint]] = {}
        child_links: set[str] = set()
        for joint in self._robot.joints:
            self._children.setdefault(joint.parent, []).append(joint)
            child_links.add(joint.child)
        roots = [link.name for link in self._robot.links if link.name not in child_links]
        if len(roots) != 1:
            raise ValueError(f"expected a single root link, found {roots!r}")
        self._root = roots[0]

    def link_meshes(self) -> dict[str, MeshRef]:
        """Entity path ``robot/<link>`` -> its single visual ``MeshRef``.

        Only links that carry a visual mesh geometry are returned.
        """
        out: dict[str, MeshRef] = {}
        for link in self._robot.links:
            for visual in link.visuals:
                if visual.mesh_filename is None:
                    continue
                path = f"robot/{link.name}"
                out[path] = MeshRef(
                    entity_path=path,
                    mesh_file=(self._mesh_root / visual.mesh_filename).resolve(),
                    origin_xyz=visual.origin_xyz.copy(),
                    origin_rpy=visual.origin_rpy.copy(),
                )
        return out

    def joint_transforms(
        self, q: Sequence[float], gripper_width: float | None
    ) -> dict[str, tuple[np.ndarray, np.ndarray]]:
        """World-absolute pose of every link for arm config ``q`` (+ gripper).

        Returns ``robot/<link>`` -> ``(translation[3], rotmat 3x3)``, relative
        to the robot base. ``q`` is the 7 arm-joint angles (rad). ``gripper_width``
        is the total finger opening in metres (each finger displaces
        ``width/2``); ``None`` is treated as fully closed.
        """
        q = np.asarray(q, float).reshape(-1)
        if q.shape[0] < 7:
            raise ValueError(f"q must have >=7 arm joints, got shape {q.shape}")

        transforms: dict[str, tuple[np.ndarray, np.ndarray]] = {}
        # Iterative DFS from the root, chaining parent-relative local transforms
        # into world-absolute 4x4 poses.
        stack: list[tuple[str, np.ndarray]] = [(self._root, np.eye(4))]
        while stack:
            link, world = stack.pop()
            transforms[f"robot/{link}"] = (
                world[:3, 3].copy(),
                world[:3, :3].copy(),
            )
            for joint in self._children.get(link, []):
                local = self._local_transform(joint, q, gripper_width)
                stack.append((joint.child, world @ local))
        return transforms

    def _local_transform(
        self, joint: _Joint, q: np.ndarray, gripper_width: float | None
    ) -> np.ndarray:
        """Parent-relative 4x4 transform for one joint at the given config."""
        origin = joint.origin
        motion = np.eye(4)
        if joint.type in ("revolute", "continuous"):
            motion[:3, :3] = _axis_angle_matrix(joint.axis, float(q[_ARM_JOINT_INDEX[joint.name]]))
        elif joint.type == "prismatic":
            travel = 0.0 if gripper_width is None else float(np.clip(gripper_width / 2.0, 0.0, _FINGER_MAX_TRAVEL))
            axis = np.asarray(joint.axis, float)
            motion[:3, 3] = axis / np.linalg.norm(axis) * travel
        # fixed joints contribute their origin only.
        return origin @ motion
