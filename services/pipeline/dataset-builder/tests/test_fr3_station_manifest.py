from pathlib import Path

from lerobot_conversion.topic_manifest import load_topic_manifest

DEPLOY = Path(__file__).resolve().parents[4] / "deployments" / "fr3_station"


def _manifest():
    return load_topic_manifest(DEPLOY / "config_station.yml", DEPLOY / "config_data_recorder.yml")


def test_action_topics_are_cartesian_pose_then_gripper():
    assert _manifest().action_topics == (
        "/fr3/follower/vr/cartesian_pose",
        "/fr3/follower/gripper/gripper_client/target_gripper_width_percent",
    )


def test_state_order_is_pose_gripper_joints_wrench():
    assert _manifest().observation_state_topics == (
        "/fr3/franka_robot_state_broadcaster/current_pose",
        "/fr3/follower/gripper/joint_states",
        "/fr3/franka_robot_state_broadcaster/measured_joint_states",
        "/fr3/franka_robot_state_broadcaster/external_wrench_in_stiffness_frame",
    )


def test_joint_velocity_recorded_raw_but_not_an_action():
    m = _manifest()
    assert "/fr3/leader/vr/joint_velocity" in m.recorder_topics  # backward-compat raw extra
    assert not any("joint_velocity" in t for t in m.action_topics)


def test_image_topics_map_ffmpeg_recording_to_processed_compressed_video():
    m = _manifest()
    # Recorder captures the H.264 .../image_rect_color/ffmpeg topics; the manifest resolves
    # them to the processed .../compressed_video topics the data-processor writes.
    assert m.observation_image_topics == (
        "/exterior_1/zed_node/rgb/compressed_video",
        "/exterior_2/zed_node/rgb/compressed_video",
        "/wrist/zed_node/rgb/compressed_video",
    )
    assert m.observation_image_aliases["/wrist/zed_node/rgb/compressed_video"] == "wrist"
