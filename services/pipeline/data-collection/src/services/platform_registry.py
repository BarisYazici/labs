"""Derive every ROS surface name this deployment owns from station config.

Single source of truth: arms come from ``embodiment.teleop_robots[].config.namespace``
(already load-bearing for the controller-coordinator clients), non-arm units from the
optional ``embodiment.platform`` block. No hardcoded namespace or mux-node strings.
"""

from __future__ import annotations

from dataclasses import dataclass

from configs.station import StationConfig

FRANKA_ARM_FOLLOWER_DEVICE: str = "franka_fr3"
SPINE_NODE: str = "/franka_spine_node"
BASE_CMD_VEL_OUT_TOPIC: str = "/swerve_drive_controller/cmd_vel_out"
BASE_ODOM_TOPIC: str = "/swerve_drive_controller/odom"

#: Default ``controller_manager`` node namespace per arm. franka_ros2's stock layout
#: gives every arm its own controller_manager under the arm's namespace, which is what
#: fr3_droid runs. ``{arm}`` expands to the arm's bare namespace.
DEFAULT_CONTROLLER_MANAGER_NAMESPACE: str = "/{arm}/controller_manager"
#: Default ``franka_robot_state_broadcaster`` controller name. Unprefixed, because with
#: one controller_manager per arm the name only has to be unique inside that arm's CM.
DEFAULT_ROBOT_STATE_BROADCASTER: str = "franka_robot_state_broadcaster"
#: Default ``ros2_control`` hardware component name per arm: none. A rig must opt in
#: (``embodiment.platform.hardware_component``) before the fault-reset flow will try to
#: re-activate a reflex-deactivated hardware component, because addressing the wrong
#: component name would fail every fault-reset instead of only the recovery step.
DEFAULT_HARDWARE_COMPONENT: str | None = None


class RegistryConfigError(RuntimeError):
    """The station configuration cannot produce a usable platform registry."""


class UnknownUnitError(RuntimeError):
    """A request referenced a unit this deployment does not declare."""


def _expand(template: str, ns: str, key: str) -> str:
    """Substitute ``{arm}`` in a station-config name template.

    Raises:
        RegistryConfigError: If the template references anything other than ``{arm}``.
    """
    try:
        return template.format(arm=ns)
    except (KeyError, IndexError, ValueError) as e:
        raise RegistryConfigError(
            f"embodiment.platform.{key} = {template!r} is not a valid name template; "
            "the only supported placeholder is '{arm}'"
        ) from e


@dataclass(frozen=True)
class ArmUnit:
    """One arm's ROS surfaces, derived by naming convention from its namespace.

    ``controller_manager_namespace`` and ``robot_state_broadcaster`` are the two
    surfaces a rig can lay out differently: fr3_droid runs one controller_manager
    per arm namespace with unprefixed controller names, while fr3_mobile_duo runs a
    single root controller_manager over one combined URDF, which forces globally
    unique (``left_``/``right_`` prefixed) controller names. Both are name templates
    from ``embodiment.platform``; the defaults reproduce the franka_ros2 stock layout
    byte-for-byte, so fr3_droid needs no configuration for them.

    ``hardware_component`` is the arm's ``ros2_control`` hardware component name, the
    thing the controller_manager deactivates when a libfranka reflex makes the read
    cycle error out ("Deactivating following hardware components ... [
    left_FrankaHardwareInterface ]"). It is ``None`` unless the rig declares one:
    every controller activation fails while that component is inactive, so the
    fault-reset flow must re-activate it first, but only against a name the rig
    actually vouched for.
    """

    name: str
    coordinator_namespace: str
    mux_node: str
    state_topic: str
    mux_status_topic: str
    controller_manager_namespace: str
    robot_state_broadcaster: str
    hardware_component: str | None = None

    @classmethod
    def from_namespace(
        cls,
        namespace: str,
        *,
        controller_manager_namespace: str = DEFAULT_CONTROLLER_MANAGER_NAMESPACE,
        robot_state_broadcaster: str = DEFAULT_ROBOT_STATE_BROADCASTER,
        hardware_component: str | None = DEFAULT_HARDWARE_COMPONENT,
    ) -> ArmUnit:
        """Build the arm's surface names from its bare namespace."""
        ns = namespace.strip("/")
        if not ns:
            raise RegistryConfigError("teleop_robots entry has an empty namespace")
        return cls(
            name=ns,
            coordinator_namespace=f"/{ns}/controller_coordinator",
            mux_node=f"/{ns}/control_source_mux",
            state_topic=f"/{ns}/controller_coordinator/state",
            mux_status_topic=f"/{ns}/control_source_mux/status",
            controller_manager_namespace=_expand(
                controller_manager_namespace, ns, "controller_manager_namespace"
            ),
            robot_state_broadcaster=_expand(robot_state_broadcaster, ns, "robot_state_broadcaster"),
            hardware_component=(
                _expand(hardware_component, ns, "hardware_component") if hardware_component else None
            ),
        )


@dataclass(frozen=True)
class PlatformRegistry:
    """Everything the backend and UI need to know about which units exist."""

    arms: tuple[ArmUnit, ...]
    has_spine: bool
    has_base: bool
    inference_enabled: bool

    @property
    def arm_names(self) -> tuple[str, ...]:
        """Arm names in declaration order."""
        return tuple(arm.name for arm in self.arms)

    def arm(self, name: str) -> ArmUnit:
        """Return the declared arm ``name``.

        Raises:
            UnknownUnitError: If no arm with that name is declared.
        """
        for arm in self.arms:
            if arm.name == name:
                return arm
        raise UnknownUnitError(f"Unknown arm {name!r}; declared arms: {list(self.arm_names)}")


def build_platform_registry(station_config: StationConfig) -> PlatformRegistry:
    """Build the registry from station config, failing loudly on unusable config.

    Raises:
        RegistryConfigError: If ``embodiment.teleop_robots`` is missing/empty or
            declares no ``franka_fr3`` follower.
    """
    teleop_robots = station_config.embodiment.teleop_robots or []
    if not teleop_robots:
        raise RegistryConfigError(
            "embodiment.teleop_robots is missing or empty in config_station.yml; "
            "it is mandatory configuration, not an optional feature flag"
        )

    namespaces: list[str] = []
    for robot in teleop_robots:
        if robot.config.follower_device != FRANKA_ARM_FOLLOWER_DEVICE:
            continue
        ns = robot.config.namespace.strip("/")
        if ns and ns not in namespaces:
            namespaces.append(ns)
    if not namespaces:
        raise RegistryConfigError(
            "No teleop_robots entry declares follower_device "
            f"{FRANKA_ARM_FOLLOWER_DEVICE!r}; the platform registry has no arms"
        )

    platform = station_config.embodiment.platform
    cm_namespace = platform.controller_manager_namespace if platform else DEFAULT_CONTROLLER_MANAGER_NAMESPACE
    state_broadcaster = platform.robot_state_broadcaster if platform else DEFAULT_ROBOT_STATE_BROADCASTER
    hardware_component = platform.hardware_component if platform else DEFAULT_HARDWARE_COMPONENT
    return PlatformRegistry(
        arms=tuple(
            ArmUnit.from_namespace(
                ns,
                controller_manager_namespace=cm_namespace,
                robot_state_broadcaster=state_broadcaster,
                hardware_component=hardware_component,
            )
            for ns in namespaces
        ),
        has_spine=bool(platform.spine) if platform else False,
        has_base=bool(platform.base) if platform else False,
        inference_enabled=bool(platform.inference) if platform else True,
    )
