from configs.station import ROSMessageType


def test_pose_stamped_ros_message_type_parses_by_value():
    assert ROSMessageType("geometry_msgs/PoseStamped") is ROSMessageType.POSE_STAMPED
