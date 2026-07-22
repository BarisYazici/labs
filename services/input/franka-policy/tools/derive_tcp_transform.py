#!/usr/bin/env python3
"""Derive the measured O_T_EE -> wrist_tcp_site rigid transform offline."""

import argparse
import json

import numpy as np
from scipy.spatial.transform import Rotation

from franka_ik import QPIKSolver


TRANSLATION_TOLERANCE_M = 0.002
ROTATION_TOLERANCE_RAD = 0.01


def pose6_to_transform(pose6):
    pose = np.asarray(pose6, dtype=float)
    if pose.shape != (6,) or not np.all(np.isfinite(pose)):
        raise ValueError("measured O_T_EE pose must be a finite shape-(6,) vector")
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_euler("xyz", pose[3:]).as_matrix()
    transform[:3, 3] = pose[:3]
    return transform


def derive_candidates(frames):
    solver = QPIKSolver(site_name="wrist_tcp_site")
    candidates = []
    for frame in frames:
        inputs = frame["inputs"]
        measured = pose6_to_transform(inputs["cartesian_position"])
        fk_position, fk_euler = solver.forward_kinematics(inputs["joint_positions"])
        fk = pose6_to_transform(np.concatenate([fk_position, fk_euler]))
        candidates.append(np.linalg.inv(measured) @ fk)
    return candidates


def mean_transform(candidates):
    transform = np.eye(4)
    transform[:3, 3] = np.mean([candidate[:3, 3] for candidate in candidates], axis=0)
    transform[:3, :3] = Rotation.from_matrix(
        [candidate[:3, :3] for candidate in candidates]
    ).mean().as_matrix()
    return transform


def residuals(candidate, mean):
    translation = float(np.linalg.norm(candidate[:3, 3] - mean[:3, 3]))
    rotation = float(
        (Rotation.from_matrix(candidate[:3, :3])
         * Rotation.from_matrix(mean[:3, :3]).inv()).magnitude()
    )
    return translation, rotation


def format_array_literal(transform):
    rows = [
        "    [" + ", ".join(f"{value:.16f}" for value in row) + "]"
        for row in transform
    ]
    return "np.array([\n" + ",\n".join(rows) + "\n], dtype=np.float64)"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("fixture")
    args = parser.parse_args()
    with open(args.fixture, encoding="utf-8") as fixture_file:
        fixture = json.load(fixture_file)

    frames = fixture["frames"]
    if not frames:
        raise ValueError("fixture contains no frames")
    candidates = derive_candidates(frames)
    mean = mean_transform(candidates)
    all_residuals = []
    for frame, candidate in zip(frames, candidates):
        translation, rotation = residuals(candidate, mean)
        all_residuals.append((translation, rotation))
        print(
            f'{frame["episode"]}#{frame["frame_index"]}: '
            f"translation_residual={translation:.16f} m "
            f"rotation_residual={rotation:.16f} rad"
        )

    if any(
        translation > TRANSLATION_TOLERANCE_M
        or rotation > ROTATION_TOLERANCE_RAD
        for translation, rotation in all_residuals
    ):
        raise SystemExit(
            "fixture/calibration inconsistency: candidate exceeds "
            f"{TRANSLATION_TOLERANCE_M:.3f} m or "
            f"{ROTATION_TOLERANCE_RAD:.2f} rad"
        )
    print("MEASURED_O_T_EE_TO_WRIST_TCP_SITE = " + format_array_literal(mean))


if __name__ == "__main__":
    main()
