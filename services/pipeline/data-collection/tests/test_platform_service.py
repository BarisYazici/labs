import pytest

from configs.station import StationConfig
from models.platform import PlatformStatus
from services.platform import PlatformService, SpineReading, SpineTransition
from services.platform_registry import build_platform_registry


def make_registry(arms=("left", "right"), spine=True, base=True, inference=False):
    teleop_robots = [
        {
            "id": f"{name}_arm",
            "type": "TELEOP_ROBOT",
            "config": {
                "namespace": name,
                "ros_message_type": "geometry_msgs/PoseStamped",
                "leader_topic": f"/{name}/leader/vr/cartesian_pose",
                "leader_device": "franka_vr",
                "follower_topic": f"/{name}/follower/vr/cartesian_pose",
                "follower_device": "franka_fr3",
            },
        }
        for name in arms
    ]
    embodiment = {"teleop_robots": teleop_robots}
    embodiment["platform"] = {"spine": spine, "base": base, "inference": inference}
    return build_platform_registry(
        StationConfig(metadata={"station_id": "t"}, embodiment=embodiment)
    )


class FakeArm:
    def __init__(self, state="IDLE", source="idle", status="active_source=idle state=idle", raises=None):
        self.state, self.source, self.status_text, self.raises = state, source, status, raises
        self.calls: list[str] = []

    def coordinator_state(self):
        if self.raises == "state":
            raise RuntimeError("controller_coordinator/state: no data (timeout)")
        return self.state

    def trigger(self, action):
        self.calls.append(action)
        if self.raises == action:
            raise RuntimeError(f"{action} timed out")
        if action == "get_ready":
            self.state = "READY"
        elif action == "start_operating":
            self.state = "FOLLOWING"
        elif action == "stop":
            self.state = "IDLE"

    def wait_for_state(self, expected, timeout_s):
        self.calls.append(f"wait:{sorted(expected)}")
        if self.state not in expected:
            raise RuntimeError(f"state is {self.state}, expected one of {sorted(expected)}")

    def get_active_source(self):
        if self.raises == "mux_get":
            raise RuntimeError("mux get_parameters timed out")
        return self.source

    def set_active_source(self, source):
        self.calls.append(f"mux:{source}")
        if self.raises == "mux_set":
            raise RuntimeError("mux rejected active_source (VR engaged)")
        self.source = source

    def mux_status(self):
        return self.status_text


class FakeSpine:
    def __init__(self, state="SwitchedOn", position=0.25, raises=None, success=True):
        self.state, self.position, self.raises, self.success = state, position, raises, success
        self.calls: list[str] = []

    def get_state(self):
        self.calls.append("get_state")
        if self.raises == "get_state":
            raise RuntimeError("service call timed out")
        return SpineReading(state=self.state, error_code="", error_description="", success=self.success)

    def get_position_m(self):
        self.calls.append("get_position")
        if self.raises == "get_position":
            raise RuntimeError("service call timed out")
        return self.position

    def switch_on(self):
        self.calls.append("switch_on")
        if self.raises == "switch_on":
            raise RuntimeError("service call timed out")
        self.state = "SwitchedOn"
        return SpineTransition(state=self.state, success=True, message="ok")

    def fault_reset(self):
        self.calls.append("fault_reset")
        if self.raises == "fault_reset":
            raise RuntimeError("service call timed out")
        self.state = "SwitchedOff"
        return SpineTransition(state=self.state, success=True, message="cleared")


class FakeBase:
    def __init__(self, twist_age=0.05, odom_age=0.02, raises=False):
        self.twist_age, self.odom_age, self.raises = twist_age, odom_age, raises

    def last_twist_age_s(self):
        if self.raises:
            raise RuntimeError("no publisher on /swerve_drive_controller/cmd_vel_out")
        return self.twist_age

    def last_odom_age_s(self):
        if self.raises:
            raise RuntimeError("no publisher on /swerve_drive_controller/odom")
        return self.odom_age


def make_service(arms=None, spine=None, base=None, registry=None):
    registry = registry or make_registry()
    arms = arms if arms is not None else {name: FakeArm() for name in registry.arm_names}
    return PlatformService(
        registry=registry,
        arm_clients=arms,
        spine_client=spine if spine is not None else (FakeSpine() if registry.has_spine else None),
        base_client=base if base is not None else (FakeBase() if registry.has_base else None),
    )


def test_status_reports_every_declared_unit():
    service = make_service()
    status = service.status()
    assert isinstance(status, PlatformStatus)
    assert list(status.arms) == ["left", "right"]
    assert status.spine is not None and status.spine.state == "SwitchedOn"
    assert status.spine.position_mm == pytest.approx(250.0)
    assert status.spine.ros_reachable is True
    assert status.base is not None and status.base.alive is True
    assert status.inference_enabled is False


def test_status_omits_spine_and_base_when_not_declared():
    registry = make_registry(arms=("fr3",), spine=False, base=False, inference=True)
    service = make_service(arms={"fr3": FakeArm()}, spine=None, base=None, registry=registry)
    status = service.status()
    assert list(status.arms) == ["fr3"]
    assert status.spine is None
    assert status.base is None
    assert status.inference_enabled is True


def test_one_broken_arm_never_faults_the_other_units():
    arms = {"left": FakeArm(state="FOLLOWING", source="vr"), "right": FakeArm(raises="state")}
    service = make_service(arms=arms)
    status = service.status()
    assert status.arms["left"].coordinator_state == "FOLLOWING"
    assert status.arms["left"].error is None
    assert status.arms["right"].error is not None
    assert "controller_coordinator/state" in status.arms["right"].error
    assert status.spine is not None and status.spine.error is None


def test_spine_ros_timeout_is_distinct_from_faulted():
    service = make_service(spine=FakeSpine(raises="get_state"))
    status = service.status()
    assert status.spine is not None
    assert status.spine.ros_reachable is False
    assert status.spine.state == "UNKNOWN"
    assert "ROS services unreachable" in status.spine.error
    assert "REST" in status.spine.error  # points the operator at the working surface


def test_spine_fault_state_is_reported_with_ros_reachable_true():
    service = make_service(spine=FakeSpine(state="Fault"))
    status = service.status()
    assert status.spine.state == "Fault"
    assert status.spine.ros_reachable is True
    assert status.spine.error is None


def test_base_goes_stale_when_no_message_is_fresh():
    service = make_service(base=FakeBase(twist_age=9.0, odom_age=9.0))
    status = service.status()
    assert status.base.alive is False
    assert status.base.last_odom_age_s == pytest.approx(9.0)


def test_base_client_failure_is_reported_per_unit():
    service = make_service(base=FakeBase(raises=True))
    status = service.status()
    assert status.base.alive is False
    assert "swerve_drive_controller" in status.base.error
    assert list(service.status().arms) == ["left", "right"]  # other units unaffected
