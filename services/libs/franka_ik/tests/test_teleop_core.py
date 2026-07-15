import numpy as np
import pytest
from franka_ik.teleop_core import normalize_euler, TeleopMapper


def test_normalize_euler_wraps_into_pi_range():
    # +pi stays, just-over-pi wraps to near -pi (the DROID roll-wrap fix)
    out = normalize_euler(np.array([np.pi + 0.1, -np.pi - 0.1, 0.0]))
    assert -np.pi < out[0] <= np.pi and -np.pi < out[1] <= np.pi
    assert np.isclose(out[0], -np.pi + 0.1, atol=1e-6)
    assert np.isclose(out[1], np.pi - 0.1, atol=1e-6)


def test_pose_to_xyz_euler_identity_quat():
    from franka_ik.teleop_core import pose_to_xyz_euler
    out = pose_to_xyz_euler([0.3, -0.2, 0.5], [0.0, 0.0, 0.0, 1.0])  # identity quat
    assert np.allclose(out[:3], [0.3, -0.2, 0.5])
    assert np.allclose(normalize_euler(out[3:]), 0.0, atol=1e-6)


def test_pose_to_xyz_euler_yaw_90deg():
    from scipy.spatial.transform import Rotation
    from franka_ik.teleop_core import pose_to_xyz_euler
    q = Rotation.from_euler("xyz", [0.0, 0.0, np.pi / 2]).as_quat()  # [x,y,z,w]
    out = pose_to_xyz_euler([0.0, 0.0, 0.0], q)
    assert np.isclose(out[5], np.pi / 2, atol=1e-6)  # yaw
    assert np.allclose(out[3:5], 0.0, atol=1e-6)      # roll,pitch ~0


class _FakeIK:
    # returns a fixed *normalized* joint velocity; integrates deterministically
    control_hz = 15

    def cartesian_velocity_to_joint_velocity(self, cart_vel6, robot_state):
        return np.full(7, 0.5)  # normalized

    def joint_velocity_to_delta(self, jv):
        return np.asarray(jv) * 0.2  # max_joint_delta = 0.2 rad/step

    def gripper_velocity_to_delta(self, gv):
        return gv * 0.25


def test_xyz_euler_to_pos_quat_roundtrips_pose_to_xyz_euler():
    from franka_ik.teleop_core import xyz_euler_to_pos_quat, pose_to_xyz_euler
    cart6 = np.array([0.4, -0.1, 0.3, 0.2, -0.5, 1.1])
    pos, quat = xyz_euler_to_pos_quat(cart6)
    assert np.allclose(pose_to_xyz_euler(pos, quat), cart6, atol=1e-9)


def test_compute_passes_through_pre_ik_target_cartesian():
    m = TeleopMapper(_FakeIK(), control_hz=15)
    rs = {"joint_positions": np.zeros(7), "joint_velocities": np.zeros(7)}
    target = np.array([0.3, -0.2, 0.5, 0.0, 0.0, 1.57])
    out = m.compute(np.zeros(7), {"target_gripper_position": 0.4,
                                  "target_cartesian_position": target}, rs)
    assert np.allclose(out["target_cartesian"], target)  # untouched by IK


def test_compute_integrates_q_target_and_scales_dq_action():
    m = TeleopMapper(_FakeIK(), control_hz=15)
    rs = {"joint_positions": np.zeros(7), "joint_velocities": np.zeros(7)}
    action7 = np.array([0, 0, 0, 0, 0, 0, 0.0])
    info = {"target_gripper_position": 0.4, "target_cartesian_position": np.zeros(6)}
    out = m.compute(action7, info, rs)
    # joint_delta = 0.5 * 0.2 = 0.1 rad/step -> q_target = 0 + 0.1
    assert np.allclose(out["q_target"], 0.1)
    # dq_action (rad/s) = joint_delta * control_hz = 0.1 * 15 = 1.5
    assert np.allclose(out["dq_action"], 1.5)
    # gripper width pct passes the absolute Quest trigger through, clipped
    assert out["gripper_width_pct"] == pytest.approx(0.4)


def test_compute_gripper_invert_and_clip():
    m = TeleopMapper(_FakeIK(), control_hz=15, gripper_invert=True)
    rs = {"joint_positions": np.zeros(7), "joint_velocities": np.zeros(7)}
    out = m.compute(np.zeros(7), {"target_gripper_position": 1.2,
                                  "target_cartesian_position": np.zeros(6)}, rs)
    assert out["gripper_width_pct"] == pytest.approx(0.0)  # invert(clip(1.2)=1.0)=0.0


# --- Full trigger -> physical gripper semantics (DROID feel: push=close, release=open) ---
#
# The end-to-end chain we are locking down:
#   right trigger (rightTrig[0]): 0.0 released -> 1.0 pushed
#     -> VRPolicy info["target_gripper_position"] = trigger value
#     -> TeleopMapper.gripper_width_pct  (with gripper_invert)
#     -> Robotiq client: command.position = 1 - width_pct
#     -> 2F-85 knuckle joint: 0.0 = OPEN, 0.8 (max) = CLOSED
# So on this rig width_pct=1.0 => OPEN and width_pct=0.0 => CLOSED, and the desired
# DROID feel (push=close) requires gripper_invert=True.

def _robotiq_command_position(width_pct):
    """Mirror robotiq_gripper_client.send_gripper_command: command.position = 1 - width_pct."""
    return 1.0 - width_pct


def _physical_is_closed(command_position):
    """2F-85 knuckle joint: 0.0 = open, increasing -> closed (clamped at 0.8)."""
    return command_position > 0.5  # well away from the 0.0 open end


@pytest.mark.parametrize(
    "trigger, expect_closed",
    [
        (1.0, True),   # trigger fully pushed -> gripper CLOSES
        (0.0, False),  # trigger released    -> gripper OPENS
        (0.9, True),   # near-pushed         -> CLOSES
        (0.1, False),  # near-released       -> OPENS
    ],
)
def test_trigger_to_physical_gripper_droid_feel(trigger, expect_closed):
    # gripper_invert=True is the shipped config_vr.yml setting for this Robotiq rig.
    m = TeleopMapper(_FakeIK(), control_hz=15, gripper_invert=True)
    rs = {"joint_positions": np.zeros(7), "joint_velocities": np.zeros(7)}
    out = m.compute(np.zeros(7), {"target_gripper_position": trigger,
                                  "target_cartesian_position": np.zeros(6)}, rs)
    cmd_pos = _robotiq_command_position(out["gripper_width_pct"])
    assert _physical_is_closed(cmd_pos) is expect_closed


def test_default_invert_false_is_backwards_regression_guard():
    # Documents WHY the config must use gripper_invert=True: with invert=False the
    # push/release mapping is reversed on this Robotiq rig (the "felt different" bug).
    m = TeleopMapper(_FakeIK(), control_hz=15, gripper_invert=False)
    rs = {"joint_positions": np.zeros(7), "joint_velocities": np.zeros(7)}
    pushed = m.compute(np.zeros(7), {"target_gripper_position": 1.0,
                                     "target_cartesian_position": np.zeros(6)}, rs)
    cmd_pos = _robotiq_command_position(pushed["gripper_width_pct"])
    assert _physical_is_closed(cmd_pos) is False  # WRONG feel: push would OPEN
