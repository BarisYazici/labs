from configs.station import ROSMessageType, TeleopRobotConfig


def test_pose_stamped_ros_message_type_parses_by_value():
    assert ROSMessageType("geometry_msgs/PoseStamped") is ROSMessageType.POSE_STAMPED


def test_teleop_bridge_can_be_disabled_for_mux_owned_follower_topic():
    config = TeleopRobotConfig.model_validate(
        {
            "namespace": "fr3",
            "ros_message_type": "std_msgs/Float32",
            "leader_topic": "/fr3/leader/gripper/target",
            "leader_device": "franka_vr",
            "follower_topic": "/fr3/follower/gripper/target",
            "follower_device": "robotiq_2f_85",
            "bridge_enabled": False,
        }
    )

    assert config.bridge_enabled is False
