"""Shared Robotiq gripper conversion conventions."""

import numpy as np

ROBOTIQ_KNUCKLE_CLOSED_RAD = 0.8


def knuckle_rad_to_closed01(knuckle_rad: float) -> float:
    """Convert raw Robotiq knuckle radians to 0=open through 1=closed."""
    return float(np.clip(knuckle_rad / ROBOTIQ_KNUCKLE_CLOSED_RAD, 0.0, 1.0))


def width_percent_to_closed01(width_percent: float) -> float:
    """Convert 1=open through 0=closed width percent to 0=open through 1=closed."""
    return float(np.clip(1.0 - width_percent, 0.0, 1.0))


def closed01_to_width_percent(closed01: float) -> float:
    """Convert 0=open through 1=closed to 1=open through 0=closed width percent."""
    return float(np.clip(1.0 - closed01, 0.0, 1.0))
