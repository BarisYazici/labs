"""Shared test fixtures.

The test environment has no ROS 2 installation, so lightweight stand-ins for
rclpy and the ROS message packages are injected into ``sys.modules`` before the
code under test is imported. On a machine with a working ROS 2 install the real
modules are used instead.
"""

import sys
from collections.abc import Callable
from unittest.mock import MagicMock

import pytest

_ROS_MODULES = (
    "rclpy",
    "rclpy.client",
    "rclpy.executors",
    "rclpy.node",
    "rclpy.publisher",
    "rclpy.qos",
    "rclpy.subscription",
    "rclpy.timer",
    "rclpy.topic_endpoint_info",
    "sensor_msgs",
    "sensor_msgs.msg",
    "controller_manager_msgs",
    "controller_manager_msgs.srv",
    "geometry_msgs",
    "geometry_msgs.msg",
    "lifecycle_msgs",
    "lifecycle_msgs.msg",
    "rcl_interfaces",
    "rcl_interfaces.msg",
    "rcl_interfaces.srv",
    "std_msgs",
    "std_msgs.msg",
    "std_srvs",
    "std_srvs.srv",
    "geometry_msgs",
    "geometry_msgs.msg",
    "sensor_msgs",
    "sensor_msgs.msg",
    "cv_bridge",
    "nav_msgs",
    "nav_msgs.msg",
    # franka_spine_msgs only exists in the jazzy-pin image. RosSpineClient imports it
    # lazily (inside __init__), so this pair is defensive: it keeps a future
    # module-scope import from silently breaking collection on a ROS-less machine.
    "franka_spine_msgs",
    "franka_spine_msgs.srv",
)


def _ros_available() -> bool:
    try:
        import rclpy  # noqa: PLC0415
        import rclpy.publisher  # noqa: F401, PLC0415
    except Exception:
        return False
    return True


if not _ros_available():
    for _module_name in _ROS_MODULES:
        sys.modules.setdefault(_module_name, MagicMock(__name__=_module_name))


from configs.station import StationConfig  # noqa: E402


@pytest.fixture
def make_station_config() -> Callable[[str], StationConfig]:
    """Return a factory building a minimal fr3-style station config for a given leader_device."""

    def _make(leader_device: str) -> StationConfig:
        return StationConfig(
            metadata={"station_id": "test_station"},
            embodiment={
                "teleop_robots": [
                    {
                        "id": "fr3_arm",
                        "type": "TELEOP_ROBOT",
                        "config": {
                            "namespace": "fr3",
                            "ros_message_type": "geometry_msgs/PoseStamped",
                            "leader_topic": "/fr3/leader/vr/cartesian_pose",
                            "leader_device": leader_device,
                            "follower_topic": "/fr3/follower/vr/cartesian_pose",
                            "follower_device": "franka_fr3",
                        },
                    },
                    {
                        "id": "fr3_gripper",
                        "type": "TELEOP_ROBOT",
                        "config": {
                            "namespace": "fr3",
                            "ros_message_type": "std_msgs/Float32",
                            "leader_topic": "/fr3/leader/gripper/target_gripper_width_percent",
                            "leader_device": leader_device,
                            "follower_topic": "/fr3/follower/gripper/target_gripper_width_percent",
                            "follower_device": "robotiq_2f_85",
                        },
                    },
                ]
            },
        )

    return _make
