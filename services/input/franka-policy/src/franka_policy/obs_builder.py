"""Observation assembly for the franka-policy node — pure transforms.

The ROS node subscribes to the 3 ZED rgb topics + robot/gripper state and feeds
plain numpy into these helpers, which build the wire observation the ACT server
expects: a contract-native 10D rot6d float32 state and a
{role: jpeg bytes} dict.

Everything here is hardware-free (numpy + cv2 only) so it unit-tests without ROS,
mirroring the franka_ik.teleop_core split.

JPEG COLOR ORDER (the load-bearing decision)
--------------------------------------------
The labs ZED node actually publishes ``rgb/image_rect_color`` as **bgra8** (4 ch,
B,G,R,A — verified: encoding=bgra8, step=W*4) DESPITE the "rgb" topic name. The
ROS node's image callback (``policy_inference_node._make_image_cb``) converts
BGRA8 -> RGB (drop alpha, reorder channels) before this module ever sees the
frame, so by the time an array reaches ``resize_and_encode``/``encode_jpegs`` it
is already a contiguous (H,W,3) RGB array (channel 0 = red) — exactly what the
code below assumes. OpenCV's ``imencode``/``imdecode`` are *channel-agnostic*:
both treat the HxWx3 array as plain BGR, but because the same (wrong-for-them)
assumption is used on encode AND decode, the byte round-trip is EXACT — the
server's ``cv2.imdecode(IMREAD_COLOR)`` recovers the identical RGB array we
encoded here.  This is precisely what the droid pipeline did (camera_server.py
encodes the ZED-worker RGB with ``cv2.imencode`` and inference_server.py decodes
with ``cv2.imdecode``; both sides comment "do NOT add a cvtColor").  So we encode
the RGB array as-is — NO cvtColor — to stay bit-identical with the
training/collection pipeline.
"""
import threading

import numpy as np

try:
    from robotiq_conventions import knuckle_rad_to_closed01
except ImportError:  # pragma: no cover - bare-file import in tests / dev runs
    import os
    import sys

    _ROBOTIQ_SRC = os.path.normpath(os.path.join(
        os.path.dirname(os.path.realpath(__file__)),
        "..", "..", "..", "..", "libs", "robotiq_conventions", "src"))
    if _ROBOTIQ_SRC not in sys.path:
        sys.path.insert(0, _ROBOTIQ_SRC)
    from robotiq_conventions import knuckle_rad_to_closed01

# Relative-then-absolute import so this module works both as a colcon-installed
# package and as a bare file on sys.path in the tests.
try:
    from .rot6d import euler_xyz_to_rot6d
except ImportError:  # pragma: no cover - bare-file import in tests / dev runs
    from rot6d import euler_xyz_to_rot6d

# The three logical camera roles the policy was trained on (ALOHA spec, left
# eye). Keys MUST be exactly this set on the wire (§5.1).
CAMERA_ROLES = ("wrist", "exterior_1", "exterior_2")


class ObservationActionGate:
    """Thread-safe validity barrier between observations and buffered actions.

    Invalidating input clears the chunk and advances an epoch. Predictions and
    timer actions tagged with an older epoch can therefore never be accepted.
    """

    def __init__(self, buffer):
        self._buffer = buffer
        self._lock = threading.Lock()
        self._valid = False
        self._epoch = 0

    def snapshot_epoch(self):
        with self._lock:
            return self._epoch

    def invalidate(self):
        with self._lock:
            self._valid = False
            self._epoch += 1
            self._buffer.clear()

    def mark_valid(self, epoch):
        with self._lock:
            if epoch != self._epoch:
                return False
            self._valid = True
            return True

    def pop_if_valid(self, enabled):
        with self._lock:
            if not enabled or not self._valid:
                return None, None, self._valid
            return self._buffer.pop(), self._epoch, True

    def push_if_current(self, epoch, actions):
        with self._lock:
            if not self._valid or epoch != self._epoch:
                return False
            self._buffer.push(actions)
            return True

    def run_if_current(self, epoch, callback):
        """Run a final publish/update atomically against invalidation."""
        with self._lock:
            if not self._valid or epoch != self._epoch:
                return False
            callback()
            return True


def resize_and_encode(rgb, size=(480, 640), quality=90):
    """Resize an RGB uint8 frame and JPEG-encode it for the wire.

    rgb:     HxWx3 uint8 RGB array (labs ZED publishes 1280x720 RGB8).
    size:    target (H, W) — default (480, 640) = the ACT training resolution.
    quality: JPEG quality 0..100 (default 90, matches the design default).

    Returns the JPEG byte string.  The array is encoded AS-IS (no BGR<->RGB
    conversion): cv2 imencode here + imdecode on the server is an exact channel
    round-trip, so the policy sees the same RGB pixels the dataset stored.
    """
    import cv2  # lazy: keep the module importable where cv2 is absent (tests)

    h, w = int(size[0]), int(size[1])
    arr = np.ascontiguousarray(rgb)
    # cv2.resize takes dsize as (W, H) — note the swap vs our (H, W) `size`.
    if arr.shape[0] != h or arr.shape[1] != w:
        arr = cv2.resize(arr, (w, h), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", arr, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        raise RuntimeError("cv2.imencode failed")
    return buf.tobytes()


def adapt_observation(
    contract,
    fk_policy_pose6,
    measured_o_t_ee_pose6,
    gripper_knuckle_rad,
):
    """Assemble the exact float32 state vector required by ``contract``."""
    fk_policy_pose6 = np.asarray(fk_policy_pose6, dtype=np.float64).reshape(6)
    measured_o_t_ee_pose6 = np.asarray(measured_o_t_ee_pose6, dtype=np.float64).reshape(6)
    if not (
        np.all(np.isfinite(fk_policy_pose6))
        and np.all(np.isfinite(measured_o_t_ee_pose6))
        and np.isfinite(gripper_knuckle_rad)
    ):
        raise ValueError(f"invalid {contract.name} observation feedback")
    pose6 = (
        fk_policy_pose6
        if contract.observation_pose_frame == "fk_policy_site"
        else measured_o_t_ee_pose6
    )
    gripper = (
        knuckle_rad_to_closed01(gripper_knuckle_rad)
        if contract.state_gripper_axis == "closed01"
        else float(gripper_knuckle_rad)
    )
    state = np.concatenate(
        [pose6[:3], euler_xyz_to_rot6d(pose6[3:]), [gripper]]
    ).astype(np.float32)
    if state.shape != (contract.state_dim,) or not np.all(np.isfinite(state)):
        raise ValueError(f"invalid {contract.name} state: shape={state.shape}")
    return state


def stale_roles(ages, max_age):
    """Return the sorted list of camera roles whose frame is older than max_age.

    ages:    {role: age_seconds} -- age of the LATEST received frame for that
             role, in the same clock the node timestamped arrivals with (see
             policy_inference_node._make_image_cb / _build_observation; NOT
             msg.header.stamp, whose clock domain may not agree with the node's).
    max_age: gate threshold in seconds. <= 0 DISABLES the gate (always returns
             [] regardless of ages) -- back-compat / bring-up with a static
             test image that never re-publishes.

    Pure function (no ROS/numpy/cv2) factored out of
    policy_inference_node._build_observation so the image-staleness gate is
    unit-testable without rclpy. Root cause this guards against (2026-07-03):
    a ZED camera died and was rebooted ~90 min later while inference kept
    running -- _build_observation only gated on frame COUNT, never frame AGE,
    so the policy silently received a frozen frame paired with live proprio.
    """
    if max_age <= 0:
        return []
    return sorted(role for role, age in ages.items() if age > max_age)


def encode_jpegs(role_images, size=(480, 640), quality=90):
    """Map {role: rgb_uint8} -> {role: jpeg_bytes}, keys exactly CAMERA_ROLES.

    Raises ValueError if the input role set is not exactly {wrist, exterior_1,
    exterior_2} — a guard against a mis-wired camera map silently shipping the
    wrong observation to the policy.
    """
    keys = set(role_images)
    if keys != set(CAMERA_ROLES):
        raise ValueError(
            "role keys %s != required %s" % (sorted(keys), list(CAMERA_ROLES))
        )
    return {role: resize_and_encode(role_images[role], size, quality)
            for role in CAMERA_ROLES}
