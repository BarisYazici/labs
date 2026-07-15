"""Observation assembly for the franka-policy node — pure transforms.

The ROS node subscribes to the 3 ZED rgb topics + robot/gripper state and feeds
plain numpy into these helpers, which build the wire observation the ACT server
expects (§5.1 of the design): a float32 state (7-dim euler or 10-dim rot6d,
per the configured action_space) and a {role: jpeg bytes} dict.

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
import numpy as np

# rot6d encode for the 10-dim state10 path (train/serve mirror of droid's
# euler_to_rot6d). Relative-then-absolute import so this module works both as a
# colcon-installed package and as a bare file on sys.path in the tests.
try:
    from .rot6d import euler_xyz_to_rot6d
except ImportError:  # pragma: no cover - bare-file import in tests / dev runs
    from rot6d import euler_xyz_to_rot6d

# The three logical camera roles the policy was trained on (ALOHA spec, left
# eye). Keys MUST be exactly this set on the wire (§5.1).
CAMERA_ROLES = ("wrist", "exterior_1", "exterior_2")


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


def build_state7(cartesian_position, gripper):
    """Assemble the policy state vector: float32 (7,) = [x,y,z, r,p,y, gripper].

    cartesian_position: (6,) [xyz, rpy] from robot_state["cartesian_position"]
        (already xyz + XYZ-euler via pose_to_xyz_euler, euler normalized).
    gripper:            scalar gripper position in [0,1] (0=open .. 1=closed).
    """
    cart = np.asarray(cartesian_position, dtype=np.float32).reshape(6)
    return np.concatenate([cart, [np.float32(gripper)]]).astype(np.float32)


def build_state10(cartesian_position, gripper):
    """Assemble the rot6d policy state: float32 (10,) = [x,y,z, rot6d(6), gripper].

    cartesian_position: (6,) [xyz, rpy] from robot_state["cartesian_position"]
        (already xyz + XYZ-euler via pose_to_xyz_euler, euler normalized).
    gripper:            scalar gripper position in [0,1] (0=open .. 1=closed).

    The rotation is re-encoded from the state euler into the wrap-free 6D form
    (Zhou et al.) the act_wrench_dagger_ft4 checkpoint trained on — EXACTLY the
    droid build_state_vec(rot6d=True) layout: [xyz, euler_xyz_to_rot6d(rpy), grip].
    """
    cart = np.asarray(cartesian_position, dtype=np.float64).reshape(6)
    rot6 = euler_xyz_to_rot6d(cart[3:6])
    return np.concatenate([cart[:3], rot6, [gripper]]).astype(np.float32)


def build_state(action_space, cartesian_position, gripper):
    """Dispatch to build_state7 / build_state10 by configured action_space.

    action_space: "euler" -> (7,) [xyz, rpy, grip]; "rot6d" -> (10,) [xyz,
    rot6d(6), grip]. The single entry point the node calls so the rest of the
    node is layout-agnostic.
    """
    if action_space == "rot6d":
        return build_state10(cartesian_position, gripper)
    return build_state7(cartesian_position, gripper)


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
