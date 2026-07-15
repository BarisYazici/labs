import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# entrypoint.sh copies config_policy.yml -> <share>/franka_policy/config/config_policy.yaml
_DEFAULT_CFG = os.path.join(
    get_package_share_directory("franka_policy"), "config", "config_policy.yaml"
)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=_DEFAULT_CFG),
        # ROS namespace for the node so its services land at
        # /fr3/franka_policy/{start_policy,stop_policy,set_parameters} — matching the
        # data-collection backend's calls and the repo's namespaced-node convention.
        # (Control/state TOPICS are absolute "/fr3/..." in the node, unaffected by this.)
        # MUST be ABSOLUTE ("/fr3", leading slash): launch_ros treats a *relative*
        # namespace ("fr3") as a push onto the node's existing namespace and the node
        # lands at /fr3/fr3/franka_policy (double) — services then unreachable from
        # the backend. An absolute namespace resolves to exactly /fr3/franka_policy.
        DeclareLaunchArgument("ros_namespace", default_value="/fr3"),
        Node(
            package="franka_policy",
            executable="policy_inference_node",
            name="franka_policy",
            namespace=LaunchConfiguration("ros_namespace"),
            output="screen",
            # Loads namespace / control_hz / endpoint / task / cadence /
            # refill_threshold / jpeg_quality / image_size / gripper_invert /
            # gripper_max_delta / output_mode / action_space / max_joint_delta /
            # camera_topics from YAML (design §8). The `/**` wildcard key in the
            # param file matches the namespaced node.
            parameters=[LaunchConfiguration("config_file")],
        ),
    ])
