"""Which frame the VR rotation delta is measured in.

Stock DROID measures the hand rotation in the frame the controller was held in at
engage (``vr_to_global_mat``), which CONJUGATES the command by that hold: the same
physical hand rotation is sent to the robot about a different axis depending on how
the controller happened to be gripped. On a mirrored duo mount the two hands are held
mirrored, so the two arms get mirrored errors -- the "left arm feels reversed" report.
``spatial_rotation`` measures the delta in the headset (spatial) frame instead, the
same reference the translation channel already uses.

The real ``_process_reading`` / ``_calculate_action`` are exercised here; none of their
math is reimplemented. ``VRPolicy.__init__`` is bypassed (``object.__new__``) because it
starts the adb reader thread.
"""
import sys
import types
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

_SRC = Path(__file__).parents[1] / "src"
sys.path.insert(0, str(_SRC))
sys.path.insert(0, str(_SRC / "third_party" / "droid"))
sys.path.insert(0, str(_SRC / "third_party" / "oculus_reader"))

#  oculus_reader.reader imports ppadb (the adb transport), a container-only dependency.
#  Nothing here ever opens a device, so a stand-in keeps the module under test
#  importable on a bare host.
if "ppadb.client" not in sys.modules:
    _ppadb = types.ModuleType("ppadb")
    _ppadb_client = types.ModuleType("ppadb.client")
    _ppadb_client.Client = object
    _ppadb.client = _ppadb_client
    sys.modules["ppadb"] = _ppadb
    sys.modules["ppadb.client"] = _ppadb_client

from droid.controllers.oculus_controller import VRPolicy, vec_to_reorder_mat  # noqa: E402

#  The shipped headset -> nominal-base axis map (rmat_reorder in every config_vr.yml).
GLOBAL_TO_ENV = vec_to_reorder_mat([-3, -1, 2, 4])
G3 = GLOBAL_TO_ENV[:3, :3]

#  Room directions as seen in the HEADSET frame (+x right, +y up, -z forward) -- the
#  frame controller poses arrive in. Roll is about FWD, pitch about RIGHT, yaw about UP.
FWD = np.array([0.0, 0.0, -1.0])
UP = np.array([0.0, 1.0, 0.0])
RIGHT = np.array([1.0, 0.0, 0.0])

#  Sagittal mirror in the nominal frame N (+y is left), i.e. how the operator's two
#  hands relate when holding the controllers mirrored.
MIRROR_N = np.diag([1.0, -1.0, 1.0])

#  Held FIXED across both ticks of a measurement so robot_quat_offset is identity and
#  the action's rotation part is the pure commanded hand delta.
ROBOT_STATE = {"cartesian_position": np.zeros(6), "gripper_position": 0.0}

#  Engage holds to sweep: yaw only, plus one general roll+pitch+yaw grip.
HOLD_SWEEP = [np.eye(3)] + [
    Rotation.from_rotvec(np.radians(d) * UP).as_matrix() for d in (15, 30, 45, 60, 90)
]


def _rot(axis, deg):
    return Rotation.from_rotvec(np.radians(deg) * np.asarray(axis, dtype=float)).as_matrix()


HOLD_SWEEP.append(_rot(UP, 25) @ _rot(RIGHT, -18) @ _rot(FWD, 32))


def _pose(rot3):
    pose = np.eye(4)
    pose[:3, :3] = rot3
    return pose


def _mirror_hold(hold_head):
    """The mirror-image of a hold, expressed back in the headset frame.

    ``MIRROR_N`` lives in N, so it is conjugated through the axis map to act on a
    headset-frame pose.
    """
    m = G3.T @ MIRROR_N @ G3
    return m @ hold_head @ m


def _policy(spatial_rotation, stock_mapping=False, controller_id="r"):
    """A VRPolicy carrying only the attributes the two methods under test read."""
    pol = object.__new__(VRPolicy)
    pol.global_to_env_mat = GLOBAL_TO_ENV
    pol.vr_to_global_mat = np.eye(4)
    pol.stock_mapping = stock_mapping
    pol.spatial_rotation = spatial_rotation
    pol.spatial_coeff = 1.0
    pol.controller_id = controller_id
    #  Unit rotation gain plus hand rotations of 12 deg keep _limit_velocity and the
    #  final clip(-1, 1) out of the way, so action[3:6] is exactly
    #  quat_to_euler(target_quat_offset) -- the commanded delta in N, which is the
    #  quantity every assertion below is about.
    pol.pos_action_gain = 1.0
    pol.rot_action_gain = 1.0
    pol.gripper_action_gain = 1.0
    pol.max_lin_vel = 1.0
    pol.max_rot_vel = 1.0
    pol.max_gripper_vel = 1.0
    pol._state = {"poses": {}, "buttons": {"rightTrig": (0.0,), "leftTrig": (0.0,)}}
    pol.update_sensor = True
    pol.reset_origin = True
    pol.robot_origin = None
    pol.vr_origin = None
    pol.vr_state = None
    return pol


def _commanded_rotation(hold, hand, spatial_rotation, stock_mapping=False, controller_id="r"):
    """The rotation VRPolicy commands in N for one physical hand rotation.

    ``hold`` is how the controller is gripped at engage and ``hand`` the rotation the
    operator then makes in the room, so the live pose is ``hand @ hold``. Returned as a
    Rotation so a caller can compare the whole rotation or only its axis.
    """
    pol = _policy(spatial_rotation, stock_mapping=stock_mapping, controller_id=controller_id)
    engage_pose = _pose(hold)
    #  What the reader thread latches at engage, then freezes for the whole grip.
    pol.vr_to_global_mat = np.linalg.inv(engage_pose)
    pol._state["poses"] = {controller_id: engage_pose}
    pol.update_sensor = True
    pol._calculate_action(ROBOT_STATE)  # captures vr_origin / robot_origin
    pol._state["poses"] = {controller_id: _pose(hand @ hold)}
    pol.update_sensor = True
    action = pol._calculate_action(ROBOT_STATE)
    return Rotation.from_euler("xyz", action[3:6])


def _axis_angle_deg(a, b):
    """Angle between two rotations' axes, in degrees."""
    va, vb = a.as_rotvec(), b.as_rotvec()
    na, nb = np.linalg.norm(va), np.linalg.norm(vb)
    assert na > 1e-9 and nb > 1e-9, "degenerate rotation, nothing was commanded"
    return float(np.degrees(np.arccos(np.clip(np.dot(va / na, vb / nb), -1.0, 1.0))))


def test_spatial_rotation_makes_the_command_hold_independent():
    hand = _rot(FWD, 12)  # a pure hand roll about the room-forward axis
    reference = _commanded_rotation(np.eye(3), hand, spatial_rotation=True)
    for hold in HOLD_SWEEP:
        got = _commanded_rotation(hold, hand, spatial_rotation=True)
        assert np.allclose(got.as_rotvec(), reference.as_rotvec(), atol=1e-9)
    #  And what it commands is the hand rotation itself, re-expressed in N.
    expected = Rotation.from_matrix(G3 @ hand @ G3.T)
    assert np.allclose(reference.as_rotvec(), expected.as_rotvec(), atol=1e-9)


def test_without_spatial_rotation_the_hold_conjugates_the_command():
    """Pins the stock behaviour so nobody rewires the default path back by accident."""
    hand = _rot(FWD, 12)
    reference = _commanded_rotation(np.eye(3), hand, spatial_rotation=False)
    for hold_deg in (15, 30, 45, 60, 90):
        got = _commanded_rotation(_rot(UP, hold_deg), hand, spatial_rotation=False)
        #  Conjugation by the hold swings the commanded axis by exactly the hold's yaw
        #  (the hand axis here is perpendicular to the yaw axis), while the magnitude
        #  of the rotation survives.
        assert abs(_axis_angle_deg(got, reference) - hold_deg) < 1e-6
        assert abs(np.linalg.norm(got.as_rotvec()) - np.radians(12)) < 1e-9
    off_axis = _axis_angle_deg(
        _commanded_rotation(_rot(UP, 30), hand, spatial_rotation=False), reference
    )
    assert off_axis >= 29.0


def test_mirrored_holds_agree_only_with_spatial_rotation():
    """The duo symptom: two hands held mirrored get mirrored rotation errors."""
    right_hold = _rot(UP, -30) @ _rot(FWD, -20)
    left_hold = _mirror_hold(right_hold)
    for axis in (RIGHT, UP, FWD):
        hand = _rot(axis, 12)
        right_on = _commanded_rotation(right_hold, hand, True, controller_id="r")
        left_on = _commanded_rotation(left_hold, hand, True, controller_id="l")
        assert np.allclose(right_on.as_rotvec(), left_on.as_rotvec(), atol=1e-9)
        right_off = _commanded_rotation(right_hold, hand, False, controller_id="r")
        left_off = _commanded_rotation(left_hold, hand, False, controller_id="l")
        assert _axis_angle_deg(right_off, left_off) > 30.0


def test_stock_mapping_ignores_spatial_rotation():
    """The DROID-dataset-faithful path must not move whatever the new flag says."""
    hold = _rot(UP, 30) @ _rot(FWD, -20)
    hand = _rot(RIGHT, 12)
    stock = _commanded_rotation(hold, hand, spatial_rotation=False, stock_mapping=True)
    stock_flagged = _commanded_rotation(hold, hand, spatial_rotation=True, stock_mapping=True)
    assert np.array_equal(stock.as_quat(), stock_flagged.as_quat())
    #  Stock is hold-relative by definition, so it must still differ from the spatial
    #  mapping -- otherwise the assertion above would pass vacuously.
    spatial = _commanded_rotation(hold, hand, spatial_rotation=True)
    assert not np.allclose(stock.as_rotvec(), spatial.as_rotvec(), atol=1e-6)
