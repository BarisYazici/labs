import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# entrypoint.sh copies config_vr.yml -> <share>/franka_vr/config/config_vr.yaml
_DEFAULT_CFG = os.path.join(
    get_package_share_directory("franka_vr"), "config", "config_vr.yaml"
)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=_DEFAULT_CFG),
        Node(
            package="franka_vr",
            executable="vr_teleop_node",
            name="franka_vr",
            output="screen",
            # Load namespace / control_hz / stock_mapping / gripper_invert from YAML.
            parameters=[LaunchConfiguration("config_file")],
        ),
    ])
