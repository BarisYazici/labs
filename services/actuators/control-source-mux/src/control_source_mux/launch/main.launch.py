import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


_DEFAULT_CFG = os.path.join(
    get_package_share_directory("control_source_mux"),
    "config",
    "config_control_source_mux.yaml",
)


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=_DEFAULT_CFG),
            # One instance per arm on multi-arm stacks (fr3_mobile_duo runs
            # /left/control_source_mux and /right/control_source_mux). The default
            # keeps the single-arm fr3_droid node name unchanged.
            DeclareLaunchArgument("namespace", default_value="/fr3"),
            Node(
                package="control_source_mux",
                executable="control_source_mux_node",
                name="control_source_mux",
                namespace=LaunchConfiguration("namespace"),
                output="screen",
                parameters=[LaunchConfiguration("config_file")],
            ),
        ]
    )
