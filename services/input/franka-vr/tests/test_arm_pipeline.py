from pathlib import Path
import sys

import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from franka_vr.arm_pipeline import (  # noqa: E402
    ArmPipelineConfig,
    apply_base_rotation,
    base_rotation_matrix,
    f_t_ee_cross_arm_warning,
    f_t_ee_translation_m,
    f_t_ee_warning,
    legacy_arm_config,
    resolve_rmat_reorder,
    rotate_pose_from_nominal,
    rotate_pose_to_nominal,
    tick_all_arms,
)

#  franka_description @ 72baf5b robots/fr3_duo/fr3_duo_mount/kinematics.yaml,
#  left arm. Shipped verbatim in deployments/fr3_mobile_duo/config_vr.yml.
MOBILE_DUO_LEFT_RPY = (-0.89334809, -0.17456074, -0.46334506)

MOBILE_DUO_CONFIG_VR = (
    Path(__file__).parents[4] / "deployments" / "fr3_mobile_duo" / "config_vr.yml"
)


def _cfg(**overrides):
    base = dict(
        key="left",
        vr_controller="left",
        source_topic="/left/source/vr/joint_states",
        engaged_topic="/left/source/vr/engaged",
        action_topic="/left/leader/vr/joint_velocity",
        cartesian_topic="/left/leader/vr/cartesian_pose",
        gripper_topic="/left/leader/gripper/gripper_client/target_gripper_width_percent",
        robot_state_topic="/left_franka_robot_state_broadcaster/robot_state",
        gripper_state_topic="/left/follower/gripper/joint_states",
        frame_id="left_fr3v2_link0",
        stock_mapping=False,
        gripper_invert=True,
        rmat_reorder=(-3, -1, 2, 4),
    )
    base.update(overrides)
    return ArmPipelineConfig(**base)


def test_right_controller_property_maps_the_hand_string():
    assert _cfg(vr_controller="right").right_controller is True
    assert _cfg(vr_controller="left").right_controller is False


def test_an_unknown_hand_is_rejected():
    with pytest.raises(ValueError, match="vr_controller"):
        _cfg(vr_controller="middle")


def test_relative_topics_are_rejected():
    # One controller manager at the root namespace serves both arms, so a relative
    # name would resolve identically for left and right.
    with pytest.raises(ValueError, match="absolute"):
        _cfg(source_topic="source/vr/joint_states")


def test_default_rmat_reorder_follows_stock_mapping():
    assert resolve_rmat_reorder(None, False) == (-3, -1, 2, 4)
    assert resolve_rmat_reorder([], False) == (-3, -1, 2, 4)
    assert resolve_rmat_reorder(None, True) == (-2, -1, -3, 4)


def test_explicit_rmat_reorder_is_used_verbatim():
    assert resolve_rmat_reorder([3, 1, 2, 4], False) == (3, 1, 2, 4)


def test_rmat_reorder_must_be_a_signed_permutation_of_1_to_4():
    for bad in ([1, 2, 3], [0, 1, 2, 4], [1, 1, 2, 4], [1, 2, 3, 5]):
        with pytest.raises(ValueError, match="rmat_reorder"):
            resolve_rmat_reorder(bad, False)


def test_base_rotation_defaults_to_identity_and_is_a_no_op():
    """fr3_droid must be byte-identical: identity rpy must not touch the action."""
    cfg = _cfg()
    assert cfg.base_rotation_rpy == (0.0, 0.0, 0.0)
    r = base_rotation_matrix(cfg.base_rotation_rpy)
    assert np.allclose(r, np.eye(3), atol=1e-12)
    action = np.array([0.1, -0.2, 0.3, 0.4, -0.5, 0.6, 0.7])
    assert np.allclose(apply_base_rotation(action, r.T), action, atol=1e-12)


def test_the_shipped_mount_rotations_are_orthonormal_and_distinct():
    """Exact values from franka_description @ 72baf5b
    robots/fr3_duo/fr3_duo_mount/kinematics.yaml."""
    left_rpy = (-0.89334809, -0.17456074, -0.46334506)
    right_rpy = (0.89334809, -0.17456074, 0.46334506)
    for rpy in (left_rpy, right_rpy):
        r = base_rotation_matrix(rpy)
        assert np.allclose(r @ r.T, np.eye(3), atol=1e-9)      # orthonormal
        assert abs(np.linalg.det(r) - 1.0) < 1e-9              # proper rotation
        assert not np.allclose(r, np.eye(3), atol=1e-6)        # actually rotates
    assert not np.allclose(base_rotation_matrix(left_rpy),
                           base_rotation_matrix(right_rpy), atol=1e-6)


def test_base_rotation_leaves_the_gripper_element_alone():
    r = base_rotation_matrix((-0.89334809, -0.17456074, -0.46334506))
    action = np.array([0.1, -0.2, 0.3, 0.4, -0.5, 0.6, 0.77])
    out = apply_base_rotation(action, r.T)
    assert out[6] == 0.77
    assert abs(np.linalg.norm(out[:3]) - np.linalg.norm(action[:3])) < 1e-12
    assert abs(np.linalg.norm(out[3:6]) - np.linalg.norm(action[3:6])) < 1e-12


def test_a_non_finite_or_wrong_length_rotation_is_rejected():
    for bad in ((0.0, 0.0), (0.0, 0.0, 0.0, 0.0), (0.0, float("nan"), 0.0)):
        with pytest.raises(ValueError, match="base_rotation_rpy"):
            _cfg(base_rotation_rpy=bad)


def test_a_source_topic_that_bypasses_the_mux_is_rejected():
    """Only control-source-mux may publish hardware follower targets."""
    with pytest.raises(ValueError, match="follower"):
        _cfg(source_topic="/left/follower/vr/joint_states")
    with pytest.raises(ValueError, match="follower"):
        _cfg(gripper_topic="/left/follower/gripper/gripper_client/target_gripper_width_percent")


def test_gains_default_to_todays_vrpolicy_values():
    cfg = _cfg()
    assert (cfg.pos_action_gain, cfg.rot_action_gain, cfg.gripper_action_gain) == (5.0, 2.0, 3.0)


def test_gains_are_per_arm_and_validated():
    left = _cfg(pos_action_gain=5.0)
    right = _cfg(pos_action_gain=4.0)
    assert left.pos_action_gain != right.pos_action_gain
    for bad in (0.0, -1.0, float("nan"), float("inf")):
        with pytest.raises(ValueError, match="pos_action_gain"):
            _cfg(pos_action_gain=bad)


def test_spatial_rotation_defaults_to_the_stock_hold_relative_frame():
    """An arm that says nothing keeps stock DROID's rotation reference."""
    assert _cfg().spatial_rotation is False


def test_the_shipped_duo_arms_both_ask_for_the_spatial_rotation_frame():
    """Both hands, or the duo gets mirrored rotation errors between the arms."""
    params = yaml.safe_load(MOBILE_DUO_CONFIG_VR.read_text())["franka_vr"]["ros__parameters"]
    for key in ("left", "right"):
        assert params["arm"][key]["spatial_rotation"] is True


def test_legacy_config_reproduces_the_exact_fr3_droid_topic_set():
    cfg = legacy_arm_config(
        namespace="fr3",
        arm_source_topic="/fr3/source/vr/joint_states",
        engaged_topic="/fr3/source/vr/engaged",
        stock_mapping=False,
        gripper_invert=True,
    )
    assert cfg.key == "fr3"
    assert cfg.vr_controller == "right"
    assert cfg.source_topic == "/fr3/source/vr/joint_states"
    assert cfg.engaged_topic == "/fr3/source/vr/engaged"
    assert cfg.action_topic == "/fr3/leader/vr/joint_velocity"
    assert cfg.cartesian_topic == "/fr3/leader/vr/cartesian_pose"
    assert cfg.gripper_topic == "/fr3/leader/gripper/gripper_client/target_gripper_width_percent"
    assert cfg.robot_state_topic == "/fr3/franka_robot_state_broadcaster/robot_state"
    assert cfg.gripper_state_topic == "/fr3/follower/gripper/joint_states"
    assert cfg.frame_id == "fr3_link0"
    assert cfg.rmat_reorder == (-3, -1, 2, 4)
    assert cfg.base_rotation_rpy == (0.0, 0.0, 0.0)
    assert (cfg.pos_action_gain, cfg.rot_action_gain, cfg.gripper_action_gain) == (5.0, 2.0, 3.0)
    assert cfg.spatial_rotation is False


def test_pose_rotation_with_the_identity_is_a_no_op():
    """fr3_droid's identity mount must leave a pose bit-for-bit alone."""
    pose = np.array([0.4, -0.1, 0.3, 0.2, -0.4, 1.1])
    eye = np.eye(3)
    assert np.allclose(rotate_pose_to_nominal(pose, eye), pose, atol=1e-12)
    assert np.allclose(rotate_pose_from_nominal(pose, eye), pose, atol=1e-12)


def test_pose_rotation_round_trips_through_the_nominal_frame():
    r = base_rotation_matrix(MOBILE_DUO_LEFT_RPY)
    for pose in (
        np.array([0.4, -0.1, 0.3, 0.2, -0.4, 1.1]),
        np.array([-0.2, 0.55, 0.02, -2.9, 0.7, 0.3]),
        np.zeros(6),
    ):
        back = rotate_pose_from_nominal(rotate_pose_to_nominal(pose, r), r)
        assert np.allclose(back[:3], pose[:3], atol=1e-12)
        # Euler round-trips through matrices, so compare the ROTATIONS, not the
        # triples -- scipy returns the canonical branch, which need not be the
        # input triple when the input is outside it.
        assert np.allclose(
            Rotation.from_euler("xyz", back[3:]).as_matrix(),
            Rotation.from_euler("xyz", pose[3:]).as_matrix(),
            atol=1e-12,
        )


def test_a_ninety_degree_yaw_mount_matches_the_hand_computed_pose():
    """R = Rz(90 deg) = [[0,-1,0],[1,0,0],[0,0,1]], so p_N = [-y, x, z]."""
    r = base_rotation_matrix((0.0, 0.0, np.pi / 2))
    out = rotate_pose_to_nominal(np.array([1.0, 2.0, 3.0, 0.0, 0.0, 0.1]), r)
    assert np.allclose(out[:3], [-2.0, 1.0, 3.0], atol=1e-12)
    # Yaws compose about the shared +z: 0.1 rad in the arm frame reads as
    # pi/2 + 0.1 in the nominal frame.
    assert np.allclose(out[3:], [0.0, 0.0, np.pi / 2 + 0.1], atol=1e-12)
    back = rotate_pose_from_nominal(out, r)
    assert np.allclose(back, [1.0, 2.0, 3.0, 0.0, 0.0, 0.1], atol=1e-12)


#  Miniature of the position half of the real loop, used by the two tests below.
#  Mirrors VRPolicy._calculate_action (pos_action = target_offset - robot_offset,
#  * pos_action_gain, _limit_velocity, clip to [-1,1]) followed by
#  MujocoIKSolver.cartesian_velocity_to_delta (renormalize, * max_lin_delta) on a
#  pure-integrator plant that lives, like the real arm, in the ARM frame.
_POS_ACTION_GAIN = 5.0      # VRPolicy default
_MAX_LIN_DELTA = 0.075      # MujocoIKSolver.max_lin_delta, metres per control step


def _closed_loop_arm_displacement(rot, hand_delta_n, steps, pre_rotate_feedback):
    p_arm = np.zeros(3)
    for _ in range(steps):
        #  The ONLY difference between the fixed and the old wiring: which frame the
        #  robot's cartesian feedback is in when VRPolicy subtracts it.
        robot_offset = rot @ p_arm if pre_rotate_feedback else p_arm
        action = _POS_ACTION_GAIN * (hand_delta_n - robot_offset)
        norm = np.linalg.norm(action)
        if norm > 1.0:
            action = action / norm
        action = np.clip(action, -1.0, 1.0)
        #  The real apply_base_rotation, on the real 7-vec shape.
        action_arm = apply_base_rotation(np.concatenate([action, np.zeros(4)]), rot.T)[:3]
        norm = np.linalg.norm(action_arm)
        if norm > 1.0:
            action_arm = action_arm / norm
        p_arm = p_arm + action_arm * _MAX_LIN_DELTA
    return p_arm


def test_the_teleop_loop_converges_to_the_commanded_hand_delta():
    """Frame-consistency of the whole correction, end to end.

    A 0.2 m hand delta commanded in the nominal frame must move the arm by
    R^T @ delta in ITS OWN frame -- i.e. by exactly the commanded delta once
    re-expressed in the nominal frame. That only holds when the robot feedback is
    pre-rotated into N before VRPolicy differences it.
    """
    r = base_rotation_matrix(MOBILE_DUO_LEFT_RPY)
    hand_delta_n = np.array([0.2, 0.0, 0.0])

    p_arm = _closed_loop_arm_displacement(r, hand_delta_n, 300, pre_rotate_feedback=True)

    assert np.allclose(p_arm, r.T @ hand_delta_n, atol=1e-9)
    assert np.allclose(r @ p_arm, hand_delta_n, atol=1e-9)


def test_the_old_post_vrpolicy_only_wiring_does_not_land_there():
    """Regression fence: rotating ONLY after the subtraction cancels the correction.

    With the arm-frame pose fed straight to VRPolicy, R^T multiplies the whole
    (target - robot) difference, so steady state is R^T(delta - p_arm) = 0, i.e. the
    arm moves by the raw nominal-frame NUMBERS in its own frame and the mount
    rotation has done nothing. Anyone who rewires it back must fail this test.
    """
    r = base_rotation_matrix(MOBILE_DUO_LEFT_RPY)
    hand_delta_n = np.array([0.2, 0.0, 0.0])

    p_arm = _closed_loop_arm_displacement(r, hand_delta_n, 300, pre_rotate_feedback=False)

    #  It converges -- to the WRONG place: the correction has degenerated to a no-op.
    assert np.allclose(p_arm, hand_delta_n, atol=1e-9)
    #  ~9.8 cm off the frame-consistent answer for this mount.
    assert np.linalg.norm(p_arm - r.T @ hand_delta_n) > 0.05


class _FakeArm:
    """Duck-types the ._ArmPipeline surface tick_all_arms needs: .cfg.key + .tick()."""

    def __init__(self, key, raises=False):
        self.cfg = _cfg(key=key)
        self.raises = raises
        self.ticks = 0

    def tick(self, node):
        self.ticks += 1
        if self.raises:
            raise RuntimeError(f"{self.cfg.key} arm blew up")


def test_tick_all_arms_isolates_one_arms_exception_from_the_rest():
    """A left-pipeline fault must not starve the right pipeline's tick.

    Without exception isolation, an unhandled exception from the first arm's
    tick() would propagate out of tick_all_arms and the second arm's tick()
    would never run for that cycle.
    """
    left = _FakeArm("left", raises=True)
    right = _FakeArm("right", raises=False)
    errors = []

    tick_all_arms([left, right], node=object(), log_error=errors.append)

    assert left.ticks == 1
    assert right.ticks == 1                 # still called despite left's exception
    assert len(errors) == 1
    assert "left" in errors[0]              # the failing arm's key is identifiable


#  Identity flange->EE, i.e. no tool frame set in Desk: the teleop loop's measured
#  point then coincides with the flange the IK controls.
IDENTITY_F_T_EE = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
#  This rig's Desk value, recovered from recorded hardware episodes by
#  tools/derive_tcp_transform.py: a pure 0.174 m translation along the flange z.
MEASURED_DROID_F_T_EE = (0.0, 0.0, 0.174, 0.0, 0.0, 0.0, 1.0)
#  Stock Franka Hand: Rz(-45 deg) and 0.1034 m. The rotation is harmless (it cancels
#  in the world-relative quat_diff); the translation is not.
FRANKA_HAND_F_T_EE = (0.0, 0.0, 0.1034, 0.0, 0.0, -0.3826834, 0.9238795)


def test_identity_flange_to_ee_raises_no_warning():
    assert f_t_ee_warning("left", IDENTITY_F_T_EE) is None


def test_a_pure_rotation_offset_raises_no_warning():
    """Only the translation can hurt the loop, so a rotation-only offset is quiet.

    quat_diff is world-relative, so a constant EE-frame rotation C cancels out of
    quat_diff(Rot_flange @ C, Rot_flange0 @ C) exactly.
    """
    rot_only = (0.0, 0.0, 0.0) + FRANKA_HAND_F_T_EE[3:]
    assert f_t_ee_translation_m(rot_only) == 0.0
    assert f_t_ee_warning("left", rot_only) is None


def test_the_rigs_recorded_desk_offset_warns_with_the_phantom_travel():
    warning = f_t_ee_warning("left", MEASURED_DROID_F_T_EE)
    assert warning is not None
    assert "left" in warning
    assert "174.0 mm" in warning                 # the offset itself
    assert "348 mm" in warning                   # the 2d phantom-translation bound


def test_a_franka_hand_offset_warns_despite_its_harmless_rotation():
    warning = f_t_ee_warning("right", FRANKA_HAND_F_T_EE)
    assert warning is not None and "103.4 mm" in warning


def test_matching_offsets_across_arms_raise_no_cross_arm_warning():
    for value in (IDENTITY_F_T_EE, MEASURED_DROID_F_T_EE):
        assert f_t_ee_cross_arm_warning([("left", value), ("right", value)]) is None


def test_one_arm_carrying_a_tool_offset_the_other_lacks_is_flagged():
    """The asymmetry that reads as 'one arm tracks worse than the other'.

    Two separate FCI robots with independent Desk state, and no config file in the
    repo records either value -- so nothing else would ever surface this.
    """
    warning = f_t_ee_cross_arm_warning(
        [("left", MEASURED_DROID_F_T_EE), ("right", IDENTITY_F_T_EE)]
    )
    assert warning is not None
    assert "left=174.0 mm" in warning and "right=0.0 mm" in warning


def test_cross_arm_check_waits_until_both_arms_have_reported():
    """A single-arm stack, and the window before the second arm's first state msg."""
    assert f_t_ee_cross_arm_warning([("fr3", IDENTITY_F_T_EE)]) is None
    assert f_t_ee_cross_arm_warning(
        [("left", MEASURED_DROID_F_T_EE), ("right", None)]
    ) is None
