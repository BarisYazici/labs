"""A WebXR-backed stand-in for OculusReader.

VRPolicy only needs `get_transformations_and_buttons()`, so a browser can replace
the APK without touching the IK, the mux or any safety layer.

One hazard this class exists to close: VRPolicy stamps freshness when it reads,
not when the pose was captured, so a frozen socket would look fresh forever. This
source therefore judges age itself, and when a frame is too old it returns no
transforms at all -- which trips VRPolicy's existing incomplete-frame skip and
lets the mux and follower watchdogs do what they already do.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable

from franka_vr.webxr_frames import SAFE_BUTTONS, decode_frame

DEFAULT_MAX_POSE_AGE_S = 0.10

_ZERO_STICK = (0.0, 0.0)


class WebXRPoseSource:
    """Holds the newest browser frame and hands it to VRPolicy on demand."""

    def __init__(
        self,
        *,
        max_pose_age_s: float = DEFAULT_MAX_POSE_AGE_S,
        dry_run: bool = False,
        clock: Callable[[], float] = time.monotonic,
        logger: Any = None,
    ) -> None:
        self._max_pose_age_s = float(max_pose_age_s)
        self._dry_run = bool(dry_run)
        self._clock = clock
        self._logger = logger
        self._lock = threading.Lock()
        self._transforms: dict = {}
        self._buttons: dict = dict(SAFE_BUTTONS)
        self._received_at: float | None = None

    def submit(self, payload: dict) -> None:
        """Store one decoded frame, timestamped on receipt.

        Receipt time avoids needing the browser's clock to agree with ours.
        """
        transforms, buttons = decode_frame(payload)
        with self._lock:
            self._transforms = transforms
            self._buttons = buttons
            self._received_at = self._clock()

    def mark_disconnected(self) -> None:
        with self._lock:
            self._transforms = {}
            self._buttons = dict(SAFE_BUTTONS)
            self._received_at = None

    def get_transformations_and_buttons(self) -> tuple[dict, dict]:
        with self._lock:
            if self._received_at is None:
                return {}, dict(SAFE_BUTTONS)
            age = self._clock() - self._received_at
            if age > self._max_pose_age_s or not self._transforms:
                return {}, dict(SAFE_BUTTONS)
            transforms = dict(self._transforms)
            buttons = dict(self._buttons)

        if self._dry_run:
            # Poses still flow so the mapping stays observable, but nothing may move:
            # the clutch gates the arms, and the sticks drive base and lift without it.
            buttons["RG"] = False
            buttons["LG"] = False
            buttons["rightJS"] = _ZERO_STICK
            buttons["leftJS"] = _ZERO_STICK
        return transforms, buttons


def select_pose_source(env: dict, apk_factory: Callable[[], Any], webxr_factory: Callable[[], Any]):
    """Pick the pose source from the environment, defaulting to today's behaviour."""
    if str(env.get("VR_POSE_SOURCE", "apk")).strip().lower() == "webxr":
        return webxr_factory()
    return apk_factory()
