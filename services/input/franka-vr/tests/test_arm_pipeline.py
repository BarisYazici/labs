from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from franka_vr.arm_pipeline import (  # noqa: E402
    ArmPipelineConfig,
    apply_base_rotation,
    base_rotation_matrix,
    legacy_arm_config,
    resolve_rmat_reorder,
    tick_all_arms,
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
