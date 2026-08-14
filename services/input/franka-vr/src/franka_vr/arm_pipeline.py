"""ROS-free per-arm teleop pipeline configuration.

One franka_vr process can drive N arms. Everything that decides WHERE an arm
publishes and HOW its VR frame maps to its base frame lives here so it is unit
testable without rclpy, and so the single-arm fr3_droid contract is pinned by a
test rather than by f-string greps in the node.
"""
from dataclasses import dataclass
import math

import numpy as np
#  Same euler convention as the rest of the teleop chain: scipy EXTRINSIC "xyz".
#  franka_ik.pose_to_xyz_euler / xyz_euler_to_pos_quat and droid.misc.transformations
#  (euler_to_quat / quat_to_euler) all use it, so a pose may cross between them
#  untouched. Imported here rather than through franka_ik so this module stays
#  importable with nothing but numpy+scipy on the path (the host test suite).
from scipy.spatial.transform import Rotation

#  DROID's original tracker->robot axis map (recorded-dataset faithful) and the
#  labs corrected map. Mirrored in VRPolicy.__init__ (oculus_controller.py:63);
#  duplicated here so config validation does not need to import VRPolicy (which
#  would start an adb reader thread).
STOCK_RMAT_REORDER = (-2, -1, -3, 4)
CORRECTED_RMAT_REORDER = (-3, -1, 2, 4)

VR_CONTROLLERS = ("left", "right")


def resolve_rmat_reorder(values, stock_mapping: bool):
    """Validate an rmat_reorder override, or fall back to the stock/corrected map.

    Each entry i means robot_axis[i] = sign * head_axis[abs(entry) - 1], so the
    four absolute values must be a permutation of 1..4. A mirrored arm mount is a
    sign flip in this vector -- that is the per-arm VR-to-arm-base rotation.
    """
    if not values:
        return STOCK_RMAT_REORDER if stock_mapping else CORRECTED_RMAT_REORDER
    try:
        entries = tuple(int(v) for v in values)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'rmat_reorder must be four integers, got {values!r}') from exc
    if len(entries) != 4:
        raise ValueError(f'rmat_reorder must have exactly 4 entries, got {entries!r}')
    if sorted(abs(e) for e in entries) != [1, 2, 3, 4]:
        raise ValueError(
            f'rmat_reorder magnitudes must be a permutation of 1..4, got {entries!r}'
        )
    return entries


def base_rotation_matrix(rpy):
    """URDF <origin rpy> convention: R = Rz(yaw) @ Ry(pitch) @ Rx(roll).

    Returns the rotation of THIS ARM'S BASE relative to the nominal upright frame that
    ``rmat_reorder`` maps the headset into. A velocity expressed in the nominal frame is
    ``R.T @ v`` in the arm's own frame -- which is what ``apply_base_rotation`` uses.
    """
    roll, pitch, yaw = (float(v) for v in rpy)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def apply_base_rotation(action7, rot_t):
    """Rotate a VRPolicy action's linear [0:3] and angular [3:6] parts by ``rot_t``.

    Element [6] is the gripper command and is scalar -- never rotated.
    """
    action = np.asarray(action7, dtype=float).copy()
    action[:3] = rot_t @ action[:3]
    action[3:6] = rot_t @ action[3:6]
    return action


def rotate_pose_to_nominal(cart6, rot):
    """Re-express an ARM-frame pose ``[x,y,z, ex,ey,ez]`` in the NOMINAL frame N.

    N is the platform ``base_link``: the upright frame that ``rmat_reorder`` maps the
    headset into, and the frame VRPolicy's hand deltas live in. ``rot`` is R from
    ``base_rotation_matrix(base_rotation_rpy)``, i.e. the arm base expressed in N, so
    ``p_N = R @ p_A`` and ``Rot_N = R @ Rot_A``. The platform is assumed LEVEL -- base
    tilt (uneven floor, suspension sag) is not modelled anywhere in this stack.

    WHY this exists: VRPolicy subtracts the robot's cartesian offset from the VR hand
    offset. The hand offset is in N, so the robot offset must be too, or the difference
    mixes two frames and the R^T applied to the resulting action over-rotates the
    feedback term (steady state degenerates to a no-op; at mount angles >= 90 deg the
    error dynamics go marginal/divergent).

    Euler in and out is scipy EXTRINSIC "xyz", matching ``pose_to_xyz_euler``.
    """
    c = np.asarray(cart6, dtype=float)
    r = np.asarray(rot, dtype=float)
    euler = Rotation.from_matrix(
        r @ Rotation.from_euler("xyz", c[3:6]).as_matrix()
    ).as_euler("xyz")
    return np.concatenate([r @ c[:3], euler])


def rotate_pose_from_nominal(cart6, rot):
    """Inverse of ``rotate_pose_to_nominal``: NOMINAL frame N -> this arm's base frame.

    Takes the SAME ``rot`` (R, arm base expressed in N) and applies R^T internally, so
    callers never have to decide which of R / R^T a given direction needs. Used on
    anything VRPolicy produced in N that must be published against an ``<arm>_link0``
    ``frame_id``.
    """
    return rotate_pose_to_nominal(cart6, np.asarray(rot, dtype=float).T)


#  Franka Desk flange->EE tolerance. 1 mm is well inside the noise of a measured
#  tool offset while still catching every value that matters: the smallest stock
#  offset (a Franka Hand) is 103.4 mm, and this rig's recorded Desk value was 174 mm.
F_T_EE_POS_TOL_M = 1e-3


def f_t_ee_translation_m(f_t_ee):
    """Length of the flange->EE translation in an ``(x,y,z,qx,qy,qz,qw)`` tuple.

    Only the TRANSLATION can hurt the teleop loop. A constant EE-frame ROTATION
    cancels identically, because ``quat_diff`` is world-relative: with
    ``Rot_EE = Rot_flange @ C`` the offset ``C`` drops out of
    ``quat_diff(Rot_EE(t), Rot_EE(0))``. So the stock Franka Hand's -45 deg is
    harmless on its own; the 103.4 mm that comes with it is not.
    """
    return math.sqrt(sum(float(v) * float(v) for v in f_t_ee[:3]))


def f_t_ee_warning(key, f_t_ee):
    """Warn text when this arm's Desk tool offset will fight teleop, else None.

    VRPolicy measures every position error at ``O_T_EE`` = flange * F_T_EE, while the
    IK controls the FLANGE (``wrist_site`` sits on ``fr3_link8``). A non-zero F_T_EE
    translation ``d`` is therefore a lever arm the loop cannot see: reorienting the
    wrist swings the measured point by up to ``2d`` while the controlled point stays
    put, and the P-law chases a displacement that never happened. F_T_EE lives in the
    robot's firmware, is set in Franka Desk, survives reboots, and NOTHING in this
    repo can read it back into config -- so the only defence is to say out loud what
    the robot is reporting.
    """
    offset = f_t_ee_translation_m(f_t_ee)
    if offset <= F_T_EE_POS_TOL_M:
        return None
    return (
        f"arm '{key}': Franka Desk reports a flange->EE offset of {offset * 1e3:.1f} mm "
        f"(xyz={tuple(round(float(v), 4) for v in f_t_ee[:3])}). Teleop IK controls the "
        f"FLANGE, so reorienting the wrist moves the MEASURED point by up to "
        f"{2 * offset * 1e3:.0f} mm while the controlled point stays put, and tracking "
        f"chases the difference. With no tool fitted, set this arm's Desk end-effector "
        f"to none/identity; with a tool fitted, expect this much phantom translation."
    )


def f_t_ee_cross_arm_warning(per_arm):
    """Warn text when two arms disagree about their tool offset, else None.

    ``per_arm`` is a sequence of ``(key, f_t_ee_or_None)``. This is the divergence that
    reads as "one arm tracks worse than the other": the arms are separate FCI robots
    with independent Desk state, so one can carry a tool offset the other does not, and
    no config file in this repo would show it.
    """
    known = [(key, value) for key, value in per_arm if value is not None]
    if len(known) < 2:
        return None
    offsets = [f_t_ee_translation_m(value) for _, value in known]
    if max(offsets) - min(offsets) <= F_T_EE_POS_TOL_M:
        return None
    detail = ", ".join(
        f"{key}={offset * 1e3:.1f} mm" for (key, _), offset in zip(known, offsets)
    )
    return (
        f"arms disagree about their Desk flange->EE offset ({detail}). The arms will "
        f"track differently from each other for this reason alone. Set every arm's Desk "
        f"end-effector to the SAME frame as the tool actually fitted."
    )


def tick_all_arms(arms, node, log_error):
    """Tick every arm pipeline, isolating one arm's exception from the rest.

    Without this, an unhandled exception from one arm's ``tick()`` would propagate
    out of the 15 Hz timer callback and skip every LATER arm's tick for that cycle
    too -- a left-pipeline fault would starve the right pipeline. ``log_error`` is a
    ``(message: str) -> None`` callable so this stays rclpy-free and unit testable;
    the caller (VRTeleopNode) supplies the throttled ``get_logger().error`` binding.
    """
    for arm in arms:
        try:
            arm.tick(node)
        except Exception:
            log_error(
                f"arm '{arm.cfg.key}' tick() raised, skipping this cycle for that arm only"
            )


@dataclass(frozen=True)
class ArmPipelineConfig:
    """Everything one arm pipeline needs, fully resolved and validated."""

    key: str
    vr_controller: str
    source_topic: str
    engaged_topic: str
    action_topic: str
    cartesian_topic: str
    gripper_topic: str
    robot_state_topic: str
    gripper_state_topic: str
    frame_id: str
    stock_mapping: bool
    gripper_invert: bool
    #  GLOBAL VR convention (headset frame -> a nominal upright Franka base). Same value
    #  for every arm; this is NOT where the mount rotation lives.
    rmat_reorder: tuple
    #  PER-ARM mount correction: nominal base frame -> this arm's actual base frame, as
    #  the URDF <origin rpy> triple. Identity default == today's single-arm behaviour.
    #  The FR3 duo mount angles are general rotations (see fr3_duo_mount/kinematics.yaml),
    #  which a signed permutation like rmat_reorder cannot express.
    base_rotation_rpy: tuple = (0.0, 0.0, 0.0)
    #  Per-arm VR feel. Spec section 3.3 requires per-arm gains: the arms are mirrored
    #  on the mount and carry different payloads, so one set of numbers is not
    #  necessarily right for both. Defaults are today's VRPolicy values
    #  (oculus_controller.py:23-32), so an arm that omits them behaves exactly as the
    #  single-arm fr3_droid stack does.
    pos_action_gain: float = 5.0
    rot_action_gain: float = 2.0
    gripper_action_gain: float = 3.0
    #  Frame the VR rotation delta is measured in (VRPolicy._process_reading).
    #  False (default) = stock DROID's controller-at-engage frame, which conjugates the
    #  command by however the controller is held. True = the headset frame, the same
    #  spatial reference the translation channel uses, so the mapping is hold-independent.
    #  A mirrored duo mount needs True: the two hands are held mirrored, so hold-relative
    #  rotation gives the two arms mirrored errors.
    spatial_rotation: bool = False

    _TOPIC_FIELDS = (
        'source_topic', 'engaged_topic', 'action_topic', 'cartesian_topic',
        'gripper_topic', 'robot_state_topic', 'gripper_state_topic',
    )

    def __post_init__(self):
        if self.vr_controller not in VR_CONTROLLERS:
            raise ValueError(
                f'{self.key}: vr_controller must be one of {VR_CONTROLLERS}, '
                f'got {self.vr_controller!r}'
            )
        for field in self._TOPIC_FIELDS:
            value = getattr(self, field)
            if not isinstance(value, str) or not value.startswith('/'):
                raise ValueError(
                    f'{self.key}.{field} must be an absolute topic (start with "/"): '
                    f'{value!r}. The mobile stack runs ONE controller manager at the '
                    f'root namespace, so a relative name resolves identically for both arms.'
                )
        object.__setattr__(self, 'rmat_reorder', tuple(self.rmat_reorder))
        if sorted(abs(int(e)) for e in self.rmat_reorder) != [1, 2, 3, 4]:
            raise ValueError(f'{self.key}: invalid rmat_reorder {self.rmat_reorder!r}')
        rpy = tuple(float(v) for v in self.base_rotation_rpy)
        if len(rpy) != 3 or not all(math.isfinite(v) for v in rpy):
            raise ValueError(
                f'{self.key}.base_rotation_rpy must be three finite radians, '
                f'got {self.base_rotation_rpy!r}'
            )
        object.__setattr__(self, 'base_rotation_rpy', rpy)
        #  The mux is the ONLY publisher of hardware follower targets
        #  (ARCHITECTURE.md section 4.2 / section 1 "Critical ownership rule"). A source
        #  topic pointing at /follower/ would bypass it entirely, so reject it in config
        #  validation rather than discovering it on a robot.
        for field in ('source_topic', 'action_topic', 'cartesian_topic', 'gripper_topic'):
            value = getattr(self, field)
            if '/follower/' in value:
                raise ValueError(
                    f'{self.key}.{field} must not publish into /follower/ '
                    f'({value!r}): control-source-mux is the sole publisher of hardware '
                    f'follower targets.'
                )
        for name in ('pos_action_gain', 'rot_action_gain', 'gripper_action_gain'):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{self.key}.{name} must be finite and positive, got {value!r}')
            object.__setattr__(self, name, value)

    @property
    def right_controller(self) -> bool:
        """The VRPolicy(right_controller=...) flag for this arm."""
        return self.vr_controller == 'right'


def legacy_arm_config(
    namespace: str,
    arm_source_topic: str,
    engaged_topic: str,
    stock_mapping: bool,
    gripper_invert: bool,
) -> ArmPipelineConfig:
    """The single-arm topic set fr3_droid has always used.

    Runs whenever the `arms` parameter is unset. Changing ANY string here changes
    a production fr3_droid topic -- tests/test_vr_source_topics.py pins them.
    """
    return ArmPipelineConfig(
        key=namespace,
        vr_controller='right',
        source_topic=arm_source_topic,
        engaged_topic=engaged_topic,
        action_topic=f'/{namespace}/leader/vr/joint_velocity',
        cartesian_topic=f'/{namespace}/leader/vr/cartesian_pose',
        gripper_topic=f'/{namespace}/leader/gripper/gripper_client/target_gripper_width_percent',
        robot_state_topic=f'/{namespace}/franka_robot_state_broadcaster/robot_state',
        gripper_state_topic=f'/{namespace}/follower/gripper/joint_states',
        frame_id=f'{namespace}_link0',
        stock_mapping=stock_mapping,
        gripper_invert=gripper_invert,
        rmat_reorder=resolve_rmat_reorder(None, stock_mapping),
        # Identity: the single-arm rig has no duo mount, so the rotation stage is a
        # no-op and fr3_droid's numbers are byte-identical to today's.
        base_rotation_rpy=(0.0, 0.0, 0.0),
        # VRPolicy's own defaults -- fr3_droid must feel byte-identical.
        pos_action_gain=5.0,
        rot_action_gain=2.0,
        gripper_action_gain=3.0,
        # Stock rotation reference: fr3_droid keeps its validated hold-relative feel
        # byte-identically. Only the mirrored duo mount needs the spatial frame.
        spatial_rotation=False,
    )
