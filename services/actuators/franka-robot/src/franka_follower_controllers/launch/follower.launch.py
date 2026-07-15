#  Copyright (c) 2026 Franka Robotics GmbH
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.

import base64
from math import pi
import os
from typing import Any

from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import (
    OnProcessExit,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import yaml

from launch import LaunchDescription, LaunchDescriptionEntity

LOWER_TORQUE_THRESHOLDS_ACCELERATION = [20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0]
LOWER_TORQUE_THRESHOLD_NOMINAL = [10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0]
LOWER_FORCE_THRESHOLDS_ACCELERATION = [20.0, 20.0, 20.0, 20.0, 20.0, 20.0]
LOWER_FORCE_THRESHOLDS_NOMINAL = [10.0, 10.0, 10.0, 10.0, 10.0, 10.0]

UPPER_TORQUE_THRESHOLDS_ACCELERATION = [40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0]
UPPER_TORQUE_THRESHOLDS_NOMINAL = [40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0]
UPPER_FORCE_THRESHOLDS_ACCELERATION = [40.0, 40.0, 40.0, 40.0, 40.0, 40.0]
UPPER_FORCE_THRESHOLDS_NOMINAL = [40.0, 40.0, 40.0, 40.0, 40.0, 40.0]

CONTROLLER_NAMES_KEY = 'controller_names'
TARGET_TOPIC_NAME_KEY = 'target_topic_name'
K_ALPHA_KEY = 'k_alpha'
K_GAINS_KEY = 'k_gains'
D_GAINS_KEY = 'd_gains'
MAX_TORQUE_ACCELERATION_KEY = 'upper_torque_thresholds_acceleration'
MAX_TORQUE_NOMINAL_KEY = 'upper_torque_thresholds_nominal'
MAX_FORCE_ACCELERATION_KEY = 'upper_force_thresholds_acceleration'
MAX_FORCE_NOMINAL_KEY = 'upper_force_thresholds_nominal'
LOAD_GRIPPER_KEY = 'load_gripper'
MOCK_HARDWARE_KEY = 'mock_hardware'
URDF_KEY = 'urdf_file'
NAMESPACE_KEY = 'namespace'
ROBOT_IP_KEY = 'robot_ip'
ARM_ID_KEY = 'arm_id'
RESET_POSITION_KEY = 'reset_position'
SYNC_AFTER_ACTIVATION_KEY = 'sync_after_activation'
ACTIVATE_CONTROLLER_KEY = 'activate_controller'

default_parameters = {
    K_ALPHA_KEY: 0.99,
    K_GAINS_KEY: [600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0],
    D_GAINS_KEY: [30.0, 30.0, 30.0, 30.0, 10.0, 10.0, 5.0],
    MAX_TORQUE_ACCELERATION_KEY: UPPER_TORQUE_THRESHOLDS_ACCELERATION,
    MAX_TORQUE_NOMINAL_KEY: UPPER_TORQUE_THRESHOLDS_NOMINAL,
    MAX_FORCE_ACCELERATION_KEY: UPPER_FORCE_THRESHOLDS_ACCELERATION,
    MAX_FORCE_NOMINAL_KEY: UPPER_FORCE_THRESHOLDS_NOMINAL,
    RESET_POSITION_KEY: [0.0, -0.25 * pi, 0.0, -0.75 * pi, 0.0, 0.5 * pi, 0.25 * pi],
    LOAD_GRIPPER_KEY: False,
    MOCK_HARDWARE_KEY: False,
    URDF_KEY: 'fr3/fr3.urdf.xacro',
    ARM_ID_KEY: '',
    ROBOT_IP_KEY: 'you_need_to_configure_the_robot_ip',
    SYNC_AFTER_ACTIVATION_KEY: True,
    ACTIVATE_CONTROLLER_KEY: False,
}


def load_yaml(file_path: str) -> dict[str, Any]:
    """Load a YAML file and return its content as a dictionary."""
    if not os.path.exists(file_path):
        raise FileNotFoundError(f'File not found: {file_path}')
    with open(file_path) as file:
        return yaml.safe_load(file)


def get_known_controller_names(context) -> list[str]:
    """Load the known controller names from the follower_controllers.yaml file."""
    complete_controller_list = load_yaml(
        PathJoinSubstitution(
            [
                FindPackageShare('franka_follower_controllers'),
                'config',
                'follower_controllers.yaml',
            ]
        ).perform(context)
    )['/**'].keys()

    return [
        item
        for item in complete_controller_list
        if item
        not in ['controller_manager', 'franka_robot_state_broadcaster', 'joint_state_broadcaster']
    ]


def cvt_to_string(input_list: list) -> str:
    """Convert a list of numbers to a comma-separated string."""
    return ', '.join(map(str, map(float, input_list)))


def cvt_to_float_list(input_list: list) -> list[float]:
    """Convert a list of strings or numbers to a list of floats."""
    return list(map(float, input_list))


def safety_controller_parameters(config) -> dict[str, Any]:
    """Client-side safety controller params (DROID/polymetis parity).

    Ported from polymetis's franka_panda_client.cpp checkStateLimits(); defaults
    are the DROID production values from
    polymetis/conf/robot_client/franka_hardware.yaml (limits: lines 39-83,
    safety_controller: lines 91-100). Applied to joint_follower_controller
    (JointFollowerController's update()/calculateTauDGains_, where the safety
    torque is added).
    """
    return {
        'safety_controller_active': bool(config.get('safety_controller_active', True)),
        'cartesian_pos_upper': cvt_to_float_list(
            config.get('cartesian_pos_upper', [1.0, 0.4, 1.0])),
        'cartesian_pos_lower': cvt_to_float_list(
            config.get('cartesian_pos_lower', [0.1, -0.4, -0.05])),
        # J6 uses FR3 limits, not DROID's PANDA values (see safe_gravity block note).
        'joint_pos_upper': cvt_to_float_list(
            config.get('joint_pos_upper', [2.80, 1.66, 2.80, -0.17, 2.80, 4.52, 2.80])),
        'joint_pos_lower': cvt_to_float_list(
            config.get('joint_pos_lower', [-2.80, -1.66, -2.80, -2.97, -2.80, 0.54, -2.80])),
        'joint_vel_safety_limit': cvt_to_float_list(
            config.get('joint_vel_safety_limit', [2.075, 2.075, 2.075, 2.075, 2.51, 2.51, 2.51])),
        'safety_margin_cartesian_pos': float(config.get('safety_margin_cartesian_pos', 0.05)),
        'safety_margin_joint_pos': float(config.get('safety_margin_joint_pos', 0.2)),
        'safety_margin_joint_vel': float(config.get('safety_margin_joint_vel', 0.5)),
        'safety_stiffness_cartesian_pos': float(
            config.get('safety_stiffness_cartesian_pos', 200.0)),
        'safety_stiffness_joint_pos': float(config.get('safety_stiffness_joint_pos', 50.0)),
        'safety_stiffness_joint_vel': float(config.get('safety_stiffness_joint_vel', 20.0)),
    }


def create_ros2_control_parameter_file(config) -> str:
    """Create a YAML configuration file for the follower controllers."""
    random_string: str = base64.urlsafe_b64encode(os.urandom(6)).decode().lower()
    target_file_name = f'/tmp/launch_params_{random_string}'

    k_gains: list[float] = cvt_to_float_list(config[K_GAINS_KEY])
    d_gains: list[float] = cvt_to_float_list(config[D_GAINS_KEY])
    reset_position: list[float] = cvt_to_float_list(config[RESET_POSITION_KEY])

    arm_id = config.get(ARM_ID_KEY, 'fr3') or 'fr3'
    arm_prefix = config.get(NAMESPACE_KEY, '') + '_' if config.get(NAMESPACE_KEY, '') else ''

    config_data = {
        '/**': {
            'joint_follower_controller': {
                'ros__parameters': {
                    'arm_id': arm_id,
                    'target_joint_states_topic_name': config[TARGET_TOPIC_NAME_KEY],
                    'k_gains': k_gains,
                    'd_gains': d_gains,
                    'k_alpha': config[K_ALPHA_KEY],
                    'sync_after_activation': config[SYNC_AFTER_ACTIVATION_KEY],
                    # Default "tcp": DROID/polymetis production evaluates the impedance
                    # Jacobian at panda_hand_tcp = flange + tcp_z_offset (see
                    # joint_follower_controller.cpp parseJacobianFrame for provenance).
                    'jacobian_frame': str(config.get('jacobian_frame', 'tcp')),
                    'tcp_z_offset': float(config.get('tcp_z_offset', 0.1034)),
                    # 100 Hz commanded-torque low-pass (DROID-style). Tunable for A/B;
                    # >=1000 disables. Default 100 if not set in the robot config.
                    'torque_lpf_cutoff_hz': float(config.get('torque_lpf_cutoff_hz', 100.0)),
                    'enable_torque_clamp': bool(config.get('enable_torque_clamp', True)),
                    'torque_limits': cvt_to_float_list(
                        config.get('torque_limits', [86.0, 86.0, 86.0, 86.0, 11.5, 11.5, 11.5])),
                    # DROID HybridJointImpedanceControl task-space gains (Kx / Kxd).
                    'cartesian_stiffness': cvt_to_float_list(
                        config.get('cartesian_stiffness', [750.0, 750.0, 750.0, 15.0, 15.0, 15.0])),
                    'cartesian_damping': cvt_to_float_list(
                        config.get('cartesian_damping', [37.0, 37.0, 37.0, 2.0, 2.0, 2.0])),
                    **safety_controller_parameters(config),
                }
            },
            # Our safe hand-guiding controller -- THE gravity-comp / ready-state
            # controller (the stock GravityCompensationExampleController is no
            # longer registered or spawned). Spawned inactive; its safety
            # parameter block (capsules, gains, limits) lives statically in
            # follower_controllers.yaml and is loaded via the spawner's
            # --param-file/parameters, not regenerated here.
            'safe_gravity_compensation_controller': {
                'ros__parameters': {
                    'robot_type': arm_prefix + arm_id,
                }
            },
            'move_to_position_controller': {
                'ros__parameters': {
                    'start_joint_configuration': reset_position,
                }
            },
        }
    }

    # rcl's YAML parser rejects anchors/aliases, which yaml.dump emits when the
    # same list object (e.g. k_gains) appears under more than one controller.
    class _NoAliasDumper(yaml.Dumper):
        def ignore_aliases(self, data):
            return True

    with open(target_file_name, 'w') as param_file:
        param_file.write(yaml.dump(config_data, Dumper=_NoAliasDumper, default_flow_style=False))

    return target_file_name


def add_ros2_control_launch_config(
    ros2_control_config: dict[str, Any],
) -> list[LaunchDescriptionEntity]:
    """Create the shared launch configuration for a single robot."""
    launch_config = []

    config_file = create_ros2_control_parameter_file(ros2_control_config)

    namespace = ros2_control_config.get(NAMESPACE_KEY, '')

    launch_config.append(
        ExecuteProcess(
            cmd=[
                [
                    FindExecutable(name='ros2'),
                    ' service call ',
                    f'{"" if not namespace else "/" + namespace}',
                    '/service_server/set_full_collision_behavior ',
                    'franka_msgs/srv/SetFullCollisionBehavior ',
                    '"{ ',
                    'lower_torque_thresholds_acceleration: ',
                    f'[{cvt_to_string(LOWER_TORQUE_THRESHOLDS_ACCELERATION)}], ',
                    'upper_torque_thresholds_acceleration: '
                    f'[{cvt_to_string(ros2_control_config[MAX_TORQUE_ACCELERATION_KEY])}], ',
                    'lower_torque_thresholds_nominal: ',
                    f'[{cvt_to_string(LOWER_TORQUE_THRESHOLD_NOMINAL)}], ',
                    'upper_torque_thresholds_nominal: ',
                    f'[{cvt_to_string(ros2_control_config[MAX_TORQUE_NOMINAL_KEY])}], ',
                    'lower_force_thresholds_acceleration: ',
                    f'[{cvt_to_string(LOWER_FORCE_THRESHOLDS_ACCELERATION)}], ',
                    'upper_force_thresholds_acceleration: ',
                    f'[{cvt_to_string(ros2_control_config[MAX_FORCE_ACCELERATION_KEY])}], ',
                    'lower_force_thresholds_nominal: ',
                    f'[{cvt_to_string(LOWER_FORCE_THRESHOLDS_NOMINAL)}], ',
                    'upper_force_thresholds_nominal: ',
                    f'[{cvt_to_string(ros2_control_config[MAX_FORCE_NOMINAL_KEY])}] ',
                    '}"',
                ]
            ],
            shell=True,
            name='set_robot_collision_behavior',
            output='both',
        )
    )

    launch_config.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare('franka_bringup'), 'launch', 'franka.launch.py']
                )
            ),
            launch_arguments={
                # Fall back to 'fr3': an empty robot_type makes franka.launch.py
                # resolve franka_description/robots//.urdf.xacro (crash loop).
                'robot_type': ros2_control_config[ARM_ID_KEY] or 'fr3',
                'arm_prefix': namespace,  # Using namespace as arm_prefix
                'namespace': namespace,
                'urdf_file': ros2_control_config[URDF_KEY],
                'robot_ip': ros2_control_config[ROBOT_IP_KEY],
                'load_gripper': str(ros2_control_config[LOAD_GRIPPER_KEY]),
                'use_fake_hardware': str(ros2_control_config[MOCK_HARDWARE_KEY]),
                'fake_sensor_commands': str(ros2_control_config[MOCK_HARDWARE_KEY]),
                'joint_sources': ','.join(['joint_states', 'franka_gripper/joint_states']),
                'joint_state_rate': str(30),
                'controllers_yaml': PathJoinSubstitution(
                    [
                        FindPackageShare('franka_follower_controllers'),
                        'config',
                        'follower_controllers.yaml',
                    ]
                ),
            }.items(),
        )
    )

    controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace=namespace,
        arguments=[
            *ros2_control_config[CONTROLLER_NAMES_KEY],
            '--controller-manager-timeout',
            '30',
            '--inactive',
            '--param-file',
            config_file,
        ],
        parameters=[
            PathJoinSubstitution(
                [
                    FindPackageShare('franka_follower_controllers'),
                    'config',
                    'follower_controllers.yaml',
                ]
            )
        ],
        output='screen',
    )
    launch_config.append(controller_spawner)

    if ros2_control_config[ACTIVATE_CONTROLLER_KEY]:
        controller_to_start = ros2_control_config[CONTROLLER_NAMES_KEY][0]

        launch_config.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=controller_spawner,
                    on_exit=[
                        LogInfo(
                            msg=(
                                f'Controller spawner is done, starting controller: {controller_to_start}'
                            )
                        ),
                        ExecuteProcess(
                            cmd=[
                                [
                                    FindExecutable(name='ros2'),
                                    ' service call ',
                                    f'{"" if not namespace else "/" + namespace}',
                                    '/controller_manager/switch_controller ',
                                    'controller_manager_msgs/srv/SwitchController ',
                                    '"{ ',
                                    'activate_controllers: ',
                                    f'[{controller_to_start}], ',
                                    'deactivate_controllers: [], ',
                                    'strictness: 1, ',
                                    'activate_asap: false, ',
                                    "timeout: {'sec': 1, 'nanosec': 0} }\"",
                                ]
                            ],
                            shell=True,
                            name='start_controller_service_call',
                            output='both',
                        ),
                    ],
                )
            ),
        )

    return launch_config


def add_controller(context) -> list[LaunchDescriptionEntity]:
    """Create the launch configuration for a follower controller."""
    raw_config = load_yaml(LaunchConfiguration('config_file').perform(context))
    known_controller_names = get_known_controller_names(context)
    print(f'Known Controllers: {known_controller_names}')

    # Detect multi-robot format: top-level keys whose values are dicts containing robot_ip.
    # e.g. config_franka_robot.yml with LEFT: {...} and RIGHT: {...} sections.
    robot_sections = [
        v for v in raw_config.values()
        if isinstance(v, dict) and ROBOT_IP_KEY in v
    ]

    if robot_sections:
        # Multi-robot config: launch each section independently
        launch_entities = []
        for section_config in robot_sections:
            controller_config = default_parameters | section_config
            controller_names = controller_config.get(CONTROLLER_NAMES_KEY)
            if not controller_names:
                raise ValueError(
                    'Each controller configuration needs to specify a list of controller names!'
                )
            if not set(controller_names).issubset(known_controller_names):
                raise ValueError(
                    f"Unknown controllers in configuration file (property '{CONTROLLER_NAMES_KEY}')!"
                    f' Known controllers are: {known_controller_names}'
                )
            launch_entities.extend(add_ros2_control_launch_config(controller_config))
        return launch_entities
    else:
        # Single-robot flat config (backwards compatible)
        controller_config = default_parameters | raw_config
        controller_names = controller_config.get(CONTROLLER_NAMES_KEY)
        if not controller_names:
            raise ValueError(
                'Each controller configuration needs to specify a list of controller names!'
            )
        if not set(controller_names).issubset(known_controller_names):
            raise ValueError(
                f"Unknown controllers in configuration file (property '{CONTROLLER_NAMES_KEY}')!"
                f' Known controllers are: {known_controller_names}'
            )
        return add_ros2_control_launch_config(controller_config)


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'config_file',
                description='Path to the robot configuration file to load',
            ),
            OpaqueFunction(function=add_controller),
        ]
    )
