"""A WebXR-backed stand-in for OculusReader.

VRPolicy only needs `get_transformations_and_buttons()`, so a browser can replace
the APK without touching the IK, the mux or any safety layer.

One hazard this class exists to close: VRPolicy stamps freshness when it reads,
not when the pose was captured, so a frozen socket would look fresh forever. This
source therefore judges age itself, and when a frame is too old it returns no
transforms at all -- which trips VRPolicy's existing incomplete-frame skip, so the
arm stops updating its target and holds the last one.

That skip is `if poses == {}: continue`, which discards the WHOLE frame including
our safe buttons: while a gap lasts, VRPolicy's `movement_enabled` keeps whatever
value it had, and a grip RELEASE cannot be delivered. So a gap that begins with the
clutch closed would end with a stale `vr_origin` and the arm would lurch by the
accumulated hand displacement on the first frame back. The re-engage handshake
below closes that: after any gap the source keeps sending complete frames (which
VRPolicy accepts) with the clutch forced open, until the operator is seen to
actually release both grips. VRPolicy therefore drops to measured-position HOLD,
and the next squeeze is a genuine toggle that resets the origin.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable

from franka_vr.webxr_frames import SAFE_BUTTONS, decode_frame

DEFAULT_MAX_POSE_AGE_S = 0.10

#  The band VR_POSE_MAX_AGE_S may be set within. This cutoff is the branch's only new
#  safety mechanism, so it must not be disable-able by a typo: 10 or 1e9 would let a
#  frozen socket look fresh forever (the exact hazard this class exists to close), and
#  anything under a WebXR frame period (~11 ms at 90 Hz) would flap on every frame.
MIN_MAX_POSE_AGE_S = 0.02
MAX_MAX_POSE_AGE_S = 0.50

_ZERO_STICK = (0.0, 0.0)


def _open_the_clutch(buttons: dict) -> None:
    """Neutralise every control an operator's hands could be holding.

    The sticks go with the grips: base and lift are gated on the coordinator state
    and stick freshness, NOT on the clutch, so leaving them live would let a "safe"
    frame drive the platform.
    """
    buttons["RG"] = False
    buttons["LG"] = False
    buttons["rightJS"] = _ZERO_STICK
    buttons["leftJS"] = _ZERO_STICK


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
        # Starts armed: a freshly connected browser may already be holding a grip,
        # and that must not engage teleop from an origin nobody chose.
        self._needs_reengage = True

    @property
    def dry_run(self) -> bool:
        """True when every control is forced neutral (VR_DRY_RUN)."""
        return self._dry_run

    def _log(self, level: str, message: str) -> None:
        """Log through whatever logger was injected (a ROS one in the node).

        Each severity gets its OWN call site because rclpy caches severity per caller
        source location: funnelling info and warning through one `emit(message)` line
        raises "Logger severity cannot be changed between calls." on the second
        severity to use it.

        And nothing here may propagate. This runs on VRPolicy's 50 Hz reader thread,
        where an escaping exception kills the thread, so no pose is ever read again and
        the arm holds its last target with no fault anywhere -- observed live as "the
        connection to the arms was gone".
        """
        if self._logger is None:
            return
        try:
            if level == "warning":
                self._logger.warning(message)
            else:
                self._logger.info(message)
        except Exception:  # noqa: BLE001 - logging must never break pose reading
            pass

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
            self._needs_reengage = True

    def get_transformations_and_buttons(self) -> tuple[dict, dict]:
        with self._lock:
            was_armed = self._needs_reengage
            stale = (
                self._received_at is None
                or not self._transforms
                or self._clock() - self._received_at > self._max_pose_age_s
            )
            if stale:
                self._needs_reengage = True
                transforms, buttons = {}, dict(SAFE_BUTTONS)
            else:
                transforms = dict(self._transforms)
                buttons = dict(self._buttons)
                # The RAW squeeze, read before any override below: dry-run forces the
                # clutch open, and that must not pass for the operator letting go.
                if was_armed and not buttons["RG"] and not buttons["LG"]:
                    self._needs_reengage = False
            needs_reengage = self._needs_reengage

        if needs_reengage and not was_armed:
            self._log("warning", "WebXR pose: frames went stale; release both grips to re-engage")
        elif was_armed and not needs_reengage:
            self._log("info", "WebXR pose: both grips released, teleop may be re-engaged")

        if needs_reengage or self._dry_run:
            # needs_reengage: a COMPLETE frame with the clutch open, so VRPolicy accepts
            # it and holds measured position rather than skipping it and keeping a stale
            # origin. dry-run: poses still flow so the mapping stays observable, but the
            # sticks must go too -- base and lift obey them without the clutch.
            _open_the_clutch(buttons)
        return transforms, buttons


def resolve_max_pose_age_s(raw: Any) -> float:
    """Validate VR_POSE_MAX_AGE_S, naming it in every failure.

    Raises rather than clamping: a value outside the band means the operator believes
    something about the staleness cutoff that is not true, and finding that out before
    the robot moves is the whole point.
    """
    if raw is None or str(raw).strip() == "":
        return DEFAULT_MAX_POSE_AGE_S
    try:
        value = float(raw)
    except (TypeError, ValueError):
        raise ValueError(
            f"VR_POSE_MAX_AGE_S must be a number of seconds, got {raw!r}"
        ) from None
    if not (MIN_MAX_POSE_AGE_S <= value <= MAX_MAX_POSE_AGE_S):
        raise ValueError(
            f"VR_POSE_MAX_AGE_S must be between {MIN_MAX_POSE_AGE_S} and "
            f"{MAX_MAX_POSE_AGE_S} seconds, got {value!r}"
        )
    return value


def select_pose_source(env: dict, apk_factory: Callable[[], Any], webxr_factory: Callable[[], Any]):
    """Pick the pose source from the environment, defaulting to today's behaviour."""
    if str(env.get("VR_POSE_SOURCE", "apk")).strip().lower() == "webxr":
        return webxr_factory()
    return apk_factory()
