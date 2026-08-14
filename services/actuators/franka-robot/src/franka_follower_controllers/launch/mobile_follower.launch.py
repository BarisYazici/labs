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
"""fr3_mobile_duo bring-up: ONE controller_manager over the combined
franka_bringup/urdf/mobile_fr3_duo.urdf.xacro (three async ros2_control hardware
components: TMR base + left_/right_ FR3v2 arms, each with its own robot_ip).

Unlike follower.launch.py -- which includes franka_bringup/franka.launch.py once
per config section and therefore gets one controller_manager PER ARM -- the mobile
platform's real-hardware topology is a single CM over a single combined URDF, so
this file inlines robot_state_publisher / joint_state_publisher / ros2_control_node
instead of including franka.launch.py.

Config contract (config_franka_robot.yml): exactly three top-level sections
BASE, LEFT, RIGHT. All three are mandatory because the upstream xacro asserts
len(robot_types) == 3 with robot_types[0] == 'tmrv0_2' and hard-codes the arm
prefixes to ['left', 'right']. To run base-only (phase 1), leave both
active_controller_names and controller_names empty on LEFT and RIGHT: the arm
hardware components still connect, but no controller claims their interfaces.
"""
import base64
from collections import namedtuple
import os
from typing import Any
from xml.etree import ElementTree

from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import xacro
import yaml

from launch import LaunchDescription, LaunchDescriptionEntity

BASE_KEY = 'BASE'
ARM_KEYS = ('LEFT', 'RIGHT')
#  Hard-coded upstream in franka_description mobile_fr3_duo_v0_2.xacro. Changing
#  these here would silently desynchronise the controller names from the URDF.
ARM_PREFIXES = ('left', 'right')
TMR_ROBOT_TYPE = 'tmrv0_2'
DEFAULT_ARM_ROBOT_TYPE = 'fr3v2'

#  Controller base names a config section may list, and whether that controller
#  needs an entry in the generated runtime parameter file.
KNOWN_ARM_CONTROLLERS = (
    'franka_robot_state_broadcaster',
    'safe_gravity_compensation_controller',
    'joint_follower_controller',
)

SpawnEntry = namedtuple('SpawnEntry', 'name active')

#  Firmware collision-behaviour thresholds. The LOWER (warning) values are launch-file
#  constants copied verbatim from follower.launch.py:43-46 so the mobile stack and the
#  fr3_droid stack arm the FCI reflex identically; the UPPER (cut-out) values come from
#  the deployment config, defaulting to follower.launch.py:48-51.
LOWER_TORQUE_THRESHOLDS_ACCELERATION = [20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0]
LOWER_TORQUE_THRESHOLD_NOMINAL = [10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0]
LOWER_FORCE_THRESHOLDS_ACCELERATION = [20.0, 20.0, 20.0, 20.0, 20.0, 20.0]
LOWER_FORCE_THRESHOLDS_NOMINAL = [10.0, 10.0, 10.0, 10.0, 10.0, 10.0]

UPPER_TORQUE_THRESHOLDS_ACCELERATION = [40.0] * 7
UPPER_TORQUE_THRESHOLDS_NOMINAL = [40.0] * 7
UPPER_FORCE_THRESHOLDS_ACCELERATION = [40.0] * 6
UPPER_FORCE_THRESHOLDS_NOMINAL = [40.0] * 6

CollisionBehaviorCall = namedtuple(
    'CollisionBehaviorCall',
    'namespace service '
    'lower_torque_acceleration upper_torque_acceleration '
    'lower_torque_nominal upper_torque_nominal '
    'lower_force_acceleration upper_force_acceleration '
    'lower_force_nominal upper_force_nominal',
)


def load_yaml(file_path: str) -> dict[str, Any]:
    """Load a YAML file and return its content as a dictionary."""
    if not os.path.exists(file_path):
        raise FileNotFoundError(f'File not found: {file_path}')
    with open(file_path) as file:
        return yaml.safe_load(file)


def _section(config: dict[str, Any], key: str) -> dict[str, Any]:
    if key not in config:
        raise KeyError(
            f'{key}: config_franka_robot.yml for the mobile stack needs all three of '
            f'{BASE_KEY}, {ARM_KEYS[0]}, {ARM_KEYS[1]} (the upstream combined URDF '
            f'requires exactly three hardware components)'
        )
    return config[key]


def build_xacro_mappings(config: dict[str, Any]) -> dict[str, str]:
    """Build the xacro mappings for franka_bringup/urdf/mobile_fr3_duo.urdf.xacro.

    robot_types / robot_ips / robot_prefixes are passed as PYTHON LIST LITERAL
    STRINGS -- the xacro does ``value="${$(arg robot_ips)}"`` on them.
    """
    base = _section(config, BASE_KEY)
    arms = [_section(config, key) for key in ARM_KEYS]

    robot_types = [TMR_ROBOT_TYPE] + [
        str(arm.get('arm_id') or DEFAULT_ARM_ROBOT_TYPE) for arm in arms
    ]
    robot_ips = [str(base['robot_ip'])] + [str(arm['robot_ip']) for arm in arms]
    mock = bool(base.get('mock_hardware', False))

    return {
        'robot_types': repr(robot_types),
        'robot_ips': repr(robot_ips),
        # Declared by the upstream xacro but unused by it (prefixes are hard-coded).
        # Passed anyway so the generated URDF matches upstream's byte-for-byte.
        'robot_prefixes': repr(['', ARM_PREFIXES[0], ARM_PREFIXES[1]]),
        # Robotiq grippers attach downstream; never load the Franka Hand.
        'hand': 'false',
        'use_fake_hardware': str(mock).lower(),
        'fake_sensor_commands': str(mock).lower(),
        # Native ros2_control async hardware: a detached read/write thread per
        # component. Upstream forces this on for mobile bring-up. Belt and
        # braces: patches/0004 in services/base/franka-ros2 also flips the
        # mobile_fr3_duo.urdf.xacro arg default to true AND hardcodes
        # is_async="true" on all three macro invocations, so a lost or
        # mistyped mapping here can never render a synchronous component.
        'is_async': 'true',
        # Async HW thread priority. Deliberately BELOW the controller_manager's
        # SCHED_FIFO 98 control thread so the HW threads never preempt it.
        'thread_priority': str(int(base.get('hw_thread_priority', 50))),
    }


#  ros2_control component name the upstream xacro gives the TMR base. Substituting
#  this one component is how an arms-only bring-up survives a base that is out of
#  service; see mock_base_component and config_franka_robot_arms_only.yml.
TMR_COMPONENT_NAME = 'TmrHardware'
MOCK_PLUGIN = 'mock_components/GenericSystem'


def mock_base_component(robot_description: str) -> str:
    """Swap the TMR base's hardware plugin for a mock, leaving both arms real.

    Needed because a base that is powered but not serving FCI does not merely fail
    -- ros2_control's ResourceManager treats ANY component that fails to initialize
    as a failure of the whole description ("Could not load and initialize hardware
    ... try to publish robot description again"), so /controller_manager/list_controllers
    never appears, every spawner times out, and NO arm controller is ever loaded.
    Removing the base's real connection is therefore the only way to reach the arms.

    A mock rather than a deletion: mock_components/GenericSystem mirrors commands
    into states, so the base and spine joints keep publishing on /joint_states and
    their TF frames stay populated instead of silently holding a default pose.

    The upstream xacro applies one `use_fake_hardware` flag to all three components,
    which would mock the arms too, and it has no per-component switch -- hence the
    surgery here instead of a mapping. It is deliberately narrow: exactly one
    component may match, and anything else raises rather than shipping a
    half-transformed description to a 1 kHz torque loop.
    """
    root = ElementTree.fromstring(robot_description)
    matches = [
        element for element in root.iter('ros2_control')
        if element.get('name') == TMR_COMPONENT_NAME
    ]
    if len(matches) != 1:
        raise RuntimeError(
            f'expected exactly one ros2_control component named '
            f'{TMR_COMPONENT_NAME!r}, found {len(matches)}. The upstream xacro '
            f'changed shape; re-check mock_base_component before running arms-only.'
        )
    component = matches[0]

    #  The async block describes a detached real-time read/write thread for an FCI
    #  link that no longer exists. A mock needs neither, and leaving it would spawn
    #  a 1 kHz thread to mirror values to itself.
    component.attrib.pop('is_async', None)
    for properties in component.findall('properties'):
        component.remove(properties)

    hardware = component.find('hardware')
    if hardware is None:
        raise RuntimeError(
            f'{TMR_COMPONENT_NAME} has no <hardware> element to replace'
        )
    #  Drop every franka-specific param (robot_ip, rate limits, version...) along
    #  with the plugin: GenericSystem rejects parameters it does not know.
    for child in list(hardware):
        hardware.remove(child)
    ElementTree.SubElement(hardware, 'plugin').text = MOCK_PLUGIN

    return ElementTree.tostring(root, encoding='unicode')


def build_spawn_plan(config: dict[str, Any]) -> list[SpawnEntry]:
    """Ordered list of (controller_name, spawn_active) for the single CM.

    Controller NAMES get the left_/right_ prefix because one controller manager
    requires globally unique names. The interface prefix is a separate concern
    handled by each controller's arm_prefix/robot_type parameters (see
    config/mobile_follower_controllers.yaml).
    """
    plan = [SpawnEntry('joint_state_broadcaster', True)]

    base = _section(config, BASE_KEY)
    if bool(base.get('swerve_enabled', True)):
        plan.append(SpawnEntry('swerve_drive_controller', True))

    #  Broadcasters for BOTH arms first (they only read), then the commanding
    #  controllers -- so franka-vr sees robot state before anything can move.
    for key, prefix in zip(ARM_KEYS, ARM_PREFIXES):
        for name in _section(config, key).get('active_controller_names') or []:
            if name not in KNOWN_ARM_CONTROLLERS:
                raise ValueError(
                    f'{key}.active_controller_names: unknown controller {name!r}; '
                    f'known: {KNOWN_ARM_CONTROLLERS}'
                )
            plan.append(SpawnEntry(f'{prefix}_{name}', True))

    for key, prefix in zip(ARM_KEYS, ARM_PREFIXES):
        for name in _section(config, key).get('controller_names') or []:
            if name not in KNOWN_ARM_CONTROLLERS:
                raise ValueError(
                    f'{key}.controller_names: unknown controller {name!r}; '
                    f'known: {KNOWN_ARM_CONTROLLERS}'
                )
            plan.append(SpawnEntry(f'{prefix}_{name}', False))

    return plan


def build_runtime_parameter_block(
    config: dict[str, Any], cross_arm_collision: bool = True
) -> dict[str, Any]:
    """The deployment-owned parameters that mobile_follower_controllers.yaml omits.

    Everything else (gains, safety limits, arm_prefix, robot_type, capsules,
    swerve limits) lives statically in mobile_follower_controllers.yaml, which the
    controller_manager loads. The two files are deliberately DISJOINT so load order
    can never matter.

    ``collision_avoidance.cross_arm.enabled`` is emitted HERE, not in the static
    YAML, and that placement is the whole point. Enabling it makes the follower
    claim the SIBLING arm's ``robot_model``/``robot_state`` state interfaces, and
    the controller_manager hard-rejects an activation that lists an unavailable
    interface -- those interfaces only appear once that arm's hardware component
    reaches CONFIGURE, so one powered-off or unreachable FR3 would otherwise block
    the OTHER arm's follower from activating at all. ``cross_arm_collision:=false``
    is the single-arm degraded mode. It has to be a runtime-file key rather than an
    override of a static one: the static YAML arrives as controller node
    ``parameter_overrides`` and the spawner's ``--param-file`` arrives as a
    ``--params-file`` argument, and rclcpp applies ``parameter_overrides`` LAST --
    so a duplicated key would silently keep the static value. Keeping the two files
    disjoint keeps the outcome deterministic.
    """
    block: dict[str, Any] = {}
    for key, prefix in zip(ARM_KEYS, ARM_PREFIXES):
        section = _section(config, key)
        if 'joint_follower_controller' not in (section.get('controller_names') or []):
            continue
        topic = str(section['target_topic_name'])
        if not topic.startswith('/'):
            raise ValueError(
                f'{key}.target_topic_name must be absolute (start with "/"): {topic!r}. '
                f'The mobile stack runs ONE controller_manager at the root namespace, '
                f'so a relative topic would resolve to /{topic} for both arms.'
            )
        block[f'{prefix}_joint_follower_controller'] = {
            'ros__parameters': {
                'target_joint_states_topic_name': topic,
                'sync_after_activation': bool(section.get('sync_after_activation', True)),
                #  Nested, not a dotted scalar key: rcl_yaml_param_parser builds
                #  parameter names from YAML nesting.
                'collision_avoidance': {
                    'cross_arm': {'enabled': bool(cross_arm_collision)},
                },
            }
        }
    return {'/**': block}


def _floats(values) -> list[float]:
    return [float(v) for v in values]


def build_collision_behavior_calls(config: dict[str, Any]) -> list[CollisionBehaviorCall]:
    """One SetFullCollisionBehavior request per COMMANDED arm.

    follower.launch.py issues this for every arm it brings up (:245-277); the mobile
    launch must not silently drop it, or the arms would run on whatever thresholds the
    controller happened to be left with. Arms with no controllers (phase-1 base-only)
    are skipped: nothing can command them.
    """
    calls = []
    for key, prefix in zip(ARM_KEYS, ARM_PREFIXES):
        section = _section(config, key)
        if not (section.get('controller_names') or []):
            continue
        calls.append(
            CollisionBehaviorCall(
                namespace=prefix,
                service=f'/{prefix}/service_server/set_full_collision_behavior',
                lower_torque_acceleration=LOWER_TORQUE_THRESHOLDS_ACCELERATION,
                upper_torque_acceleration=_floats(section.get(
                    'upper_torque_thresholds_acceleration',
                    UPPER_TORQUE_THRESHOLDS_ACCELERATION)),
                lower_torque_nominal=LOWER_TORQUE_THRESHOLD_NOMINAL,
                upper_torque_nominal=_floats(section.get(
                    'upper_torque_thresholds_nominal', UPPER_TORQUE_THRESHOLDS_NOMINAL)),
                lower_force_acceleration=LOWER_FORCE_THRESHOLDS_ACCELERATION,
                upper_force_acceleration=_floats(section.get(
                    'upper_force_thresholds_acceleration',
                    UPPER_FORCE_THRESHOLDS_ACCELERATION)),
                lower_force_nominal=LOWER_FORCE_THRESHOLDS_NOMINAL,
                upper_force_nominal=_floats(section.get(
                    'upper_force_thresholds_nominal', UPPER_FORCE_THRESHOLDS_NOMINAL)),
            )
        )
    return calls


def write_runtime_parameter_file(
    config: dict[str, Any], cross_arm_collision: bool = True
) -> str:
    """Serialise build_runtime_parameter_block() to a temp file for the spawner."""
    random_string = base64.urlsafe_b64encode(os.urandom(6)).decode().lower()
    target_file_name = f'/tmp/mobile_launch_params_{random_string}.yaml'

    class _NoAliasDumper(yaml.Dumper):
        # rcl's YAML parser rejects anchors/aliases.
        def ignore_aliases(self, data):
            return True

    with open(target_file_name, 'w') as param_file:
        param_file.write(
            yaml.dump(
                build_runtime_parameter_block(config, cross_arm_collision),
                Dumper=_NoAliasDumper,
                default_flow_style=False,
            )
        )
    return target_file_name


def parse_bool_argument(value: str, name: str) -> bool:
    """Strict launch-argument boolean.

    Deliberately NOT ``value.lower() == 'true'``: a typo like ``cross_arm_collision:=fasle``
    would then silently mean "false" and quietly drop a safety feature.
    """
    lowered = str(value).strip().lower()
    if lowered in ('true', '1', 'yes'):
        return True
    if lowered in ('false', '0', 'no'):
        return False
    raise ValueError(f'{name} must be true or false (got {value!r})')


def _launch_setup(context) -> list[LaunchDescriptionEntity]:
    config = load_yaml(LaunchConfiguration('config_file').perform(context))

    controllers_yaml = PathJoinSubstitution(
        [
            FindPackageShare('franka_follower_controllers'),
            'config',
            'mobile_follower_controllers.yaml',
        ]
    ).perform(context)

    urdf_path = PathJoinSubstitution(
        [FindPackageShare('franka_bringup'), 'urdf', 'mobile_fr3_duo.urdf.xacro']
    ).perform(context)

    mappings = build_xacro_mappings(config)
    robot_description = xacro.process_file(urdf_path, mappings=mappings).toprettyxml(indent='  ')
    if bool(_section(config, BASE_KEY).get('mock_base_hardware', False)):
        robot_description = mock_base_component(robot_description)

    #  ros2_control_node reads these as plain node parameters (upstream does the
    #  same); they are Python lists here, not the literal strings the xacro needs.
    robot_types_list = [TMR_ROBOT_TYPE] + [
        str(_section(config, k).get('arm_id') or DEFAULT_ARM_ROBOT_TYPE) for k in ARM_KEYS
    ]
    robot_prefixes_list = ['', ARM_PREFIXES[0], ARM_PREFIXES[1]]

    cross_arm_collision = parse_bool_argument(
        LaunchConfiguration('cross_arm_collision').perform(context), 'cross_arm_collision'
    )
    param_file = write_runtime_parameter_file(config, cross_arm_collision)
    plan = build_spawn_plan(config)

    entities: list[LaunchDescriptionEntity] = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            parameters=[
                {
                    'source_list': ['franka/joint_states'],
                    'rate': int(_section(config, BASE_KEY).get('joint_state_rate', 30)),
                }
            ],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[
                controllers_yaml,
                {'robot_types': robot_types_list},
                {'robot_prefixes': robot_prefixes_list},
            ],
            #  joint_state_broadcaster publishes /joint_states; remap it so
            #  joint_state_publisher aggregates it instead of echoing itself.
            remappings=[('joint_states', 'franka/joint_states')],
            output={'stdout': 'screen', 'stderr': 'screen'},
        ),
    ]

    #  NOTE: franka_hardware does NOT ship a standalone `franka_param_service_server`
    #  executable -- FrankaParamServiceServer has no main() and its constructor takes
    #  the live `std::shared_ptr<Robot>` owned by FrankaHardwareInterface, so it
    #  cannot be instantiated out-of-process. FrankaHardwareInterface::on_init()
    #  already spins one up internally per arm hardware component (in the
    #  try/catch that reads the "prefix" hardware_parameter, immediately followed
    #  by the FrankaParamServiceServer construction -- re-verified against the
    #  currently pinned v3.4.0 image at lines 392/411; franka_ros2.dockerfile
    #  re-clones the tag fresh on every build, so treat exact line numbers as
    #  approximate and re-grep franka_hardware_interface.cpp if this ever needs
    #  re-checking), namespaced from the same `prefix` ros2_control param this
    #  launch file passes via robot_prefixes_list -- exactly the
    #  "one per arm, in that arm's ROS namespace" layout the removed comment here
    #  described, just created a layer lower than this launch file. A prior version
    #  of this file additionally tried to launch it as a separate
    #  `Node(package='franka_hardware', executable='franka_param_service_server')`
    #  per arm; that executable does not exist in the built image
    #  ("libexec directory ... does not exist"), which restart-looped
    #  franka-robot-mobile as soon as an arm config had any controller_names
    #  (Task 13 bring-up). Fixed by deleting the redundant/broken spawn -- the
    #  internal one already covers it, matching follower.launch.py's single-arm
    #  behavior (which never spawns this node either).

    #  Arm the FCI collision reflex before any controller is activated. Same request
    #  and same values as follower.launch.py:245-277.
    def _csv(values):
        return ', '.join(str(float(v)) for v in values)

    for call in build_collision_behavior_calls(config):
        entities.append(
            ExecuteProcess(
                cmd=[[
                    FindExecutable(name='ros2'),
                    ' service call ', call.service, ' ',
                    'franka_msgs/srv/SetFullCollisionBehavior ',
                    '"{ ',
                    f'lower_torque_thresholds_acceleration: [{_csv(call.lower_torque_acceleration)}], ',
                    f'upper_torque_thresholds_acceleration: [{_csv(call.upper_torque_acceleration)}], ',
                    f'lower_torque_thresholds_nominal: [{_csv(call.lower_torque_nominal)}], ',
                    f'upper_torque_thresholds_nominal: [{_csv(call.upper_torque_nominal)}], ',
                    f'lower_force_thresholds_acceleration: [{_csv(call.lower_force_acceleration)}], ',
                    f'upper_force_thresholds_acceleration: [{_csv(call.upper_force_acceleration)}], ',
                    f'lower_force_thresholds_nominal: [{_csv(call.lower_force_nominal)}], ',
                    f'upper_force_thresholds_nominal: [{_csv(call.upper_force_nominal)}] ',
                    '}"',
                ]],
                shell=True,
                name=f'set_collision_behavior_{call.namespace}',
                output='both',
            )
        )

    active = [entry.name for entry in plan if entry.active]
    inactive = [entry.name for entry in plan if not entry.active]

    if active:
        entities.append(
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[*active, '--controller-manager-timeout', '30',
                           '--param-file', param_file],
                output='screen',
            )
        )
    if inactive:
        entities.append(
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[*inactive, '--controller-manager-timeout', '30', '--inactive',
                           '--param-file', param_file],
                output='screen',
            )
        )

    return entities


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'config_file',
                description='Path to the mobile robot configuration file to load '
                            '(BASE / LEFT / RIGHT sections)',
            ),
            DeclareLaunchArgument(
                'cross_arm_collision',
                default_value='true',
                description='Arm-vs-arm capsule collision avoidance in the joint follower. '
                            'Set false for SINGLE-ARM DEGRADED MODE: each follower then '
                            'claims only its own arm\'s robot_model interfaces, so a '
                            'powered-off or unreachable sibling FR3 no longer blocks this '
                            'arm\'s follower from activating. The spine-column repeller and '
                            'every joint reflex stay active either way.',
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
