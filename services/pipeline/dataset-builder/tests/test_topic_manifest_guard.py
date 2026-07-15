import pytest

from lerobot_conversion.topic_manifest import (
    DatasetTopicManifest,
    _to_processed_video_topic,
    validate_required_topics,
)


def _manifest(image_topics=()):
    return DatasetTopicManifest(
        observation_image_topics=image_topics, ignored_topics=frozenset(), recorder_topics=frozenset(),
        observation_image_aliases={}, observation_state_aliases={},
        observation_state_topics=("/fr3/franka_robot_state_broadcaster/current_pose",),
        action_topics=("/fr3/follower/vr/cartesian_pose",),
    )


def test_legacy_bag_without_pose_topics_fails_loud():
    with pytest.raises(ValueError, match="cartesian_pose"):
        validate_required_topics(_manifest(), set(), {"/fr3/follower/vr/joint_velocity"})


def test_complete_bag_passes():
    validate_required_topics(_manifest(),
        {"/fr3/franka_robot_state_broadcaster/current_pose"}, {"/fr3/follower/vr/cartesian_pose"})


def test_ffmpeg_recording_topic_maps_to_processed_compressed_video():
    assert (
        _to_processed_video_topic("/wrist/zed_node/rgb/image_rect_color/ffmpeg")
        == "/wrist/zed_node/rgb/compressed_video"
    )
    # Legacy raw-Image recording still maps to the same processed topic.
    assert (
        _to_processed_video_topic("/wrist/zed_node/rgb/image_rect_color")
        == "/wrist/zed_node/rgb/compressed_video"
    )


def test_bag_missing_ffmpeg_video_topic_fails_loud():
    m = _manifest(image_topics=("/wrist/zed_node/rgb/compressed_video",))
    state = {"/fr3/franka_robot_state_broadcaster/current_pose"}
    action = {"/fr3/follower/vr/cartesian_pose"}
    with pytest.raises(ValueError, match="image:/wrist/zed_node/rgb/compressed_video"):
        validate_required_topics(m, state, action, extracted_image_topics=set())
    # Present -> passes.
    validate_required_topics(m, state, action, extracted_image_topics={"/wrist/zed_node/rgb/compressed_video"})
