"""Node-level regressions for the relay path under the 1 kHz robot-state stream.

These need a sourced ROS 2 environment, so they run inside the
control-source-mux image and skip on a bare host, where the pure-python
core/launch tests still run:

    docker compose -f services/actuators/control-source-mux/docker-compose.yml \
      run --rm --entrypoint bash control-source-mux -lc \
      'source /opt/ros/jazzy/setup.bash && \
       source /workspace/franka_ros2_src/install/setup.bash && \
       PYTHONPATH=/tests/src python3 -m pytest /tests/tests -q'
"""
import statistics
import threading
import time

import pytest

pytest.importorskip("rclpy")

import rclpy  # noqa: E402
from franka_msgs.msg import FrankaRobotState  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

from control_source_mux import mux_node as mux_node_module  # noqa: E402
from control_source_mux.mux_node import (  # noqa: E402
    RT_QOS,
    STATUS_QOS,
    ControlSourceMuxNode,
    _make_executor,
)

CONTROL_HZ = 50.0
TICK_S = 1.0 / CONTROL_HZ
ROBOT_STATE_HZ = 1000.0
JOINTS = [f"fr3_joint{index}" for index in range(1, 8)]


def _robot_state() -> FrankaRobotState:
    state = FrankaRobotState()
    for joint_state in (
        state.measured_joint_state,
        state.desired_joint_state,
        state.measured_joint_motor_state,
        state.tau_ext_hat_filtered,
    ):
        joint_state.name = list(JOINTS)
        joint_state.position = [0.1 * index for index in range(7)]
        joint_state.velocity = [0.0] * 7
        joint_state.effort = [0.0] * 7
    state.ddq_d = [0.0] * 7
    state.dtau_j = [0.0] * 7
    return state


class _Harness(Node):
    """Publishes the mux inputs and timestamps every relayed output."""

    def __init__(self):
        super().__init__("mux_test_harness")
        self.robot_state_publisher = self.create_publisher(
            FrankaRobotState,
            "/fr3/franka_robot_state_broadcaster/robot_state",
            RT_QOS,
        )
        self.arm_publisher = self.create_publisher(
            JointState, "/fr3/source/vr/joint_states", RT_QOS
        )
        self.engaged_publisher = self.create_publisher(
            Bool, "/fr3/source/vr/engaged", RT_QOS
        )
        # (mux publish stamp in ns, relayed positions). The mux stamp -- not the
        # harness callback time -- isolates the node under test from the
        # scheduling of this single-process harness.
        self.outputs: list[tuple[int, tuple[float, ...]]] = []
        self.statuses: list[str] = []
        self.create_subscription(
            JointState,
            "/fr3/follower/vr/joint_states",
            self._on_output,
            RT_QOS,
        )
        self.create_subscription(
            String, "/fr3/control_source_mux/status", self._on_status, STATUS_QOS
        )

    def _on_output(self, message: JointState):
        stamp = message.header.stamp
        self.outputs.append(
            (stamp.sec * 10**9 + stamp.nanosec, tuple(message.position))
        )

    def now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def _on_status(self, message: String):
        self.statuses.append(message.data)

    def publish_arm(self, first_position: float):
        target = JointState()
        target.name = list(JOINTS)
        target.position = [first_position] + [0.3 * index for index in range(1, 7)]
        self.arm_publisher.publish(target)

    def wait_for_output(self, first_position: float, timeout_s: float):
        """Return the mux publish stamp (ns) of the relayed target, or None."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            for stamp_ns, position in self.outputs:
                if position and position[0] == first_position:
                    return stamp_ns
            time.sleep(0.001)
        return None


class _Fixture:
    def __init__(self, mux: ControlSourceMuxNode, harness: _Harness):
        self.mux = mux
        self.harness = harness
        self.deserializations = 0
        self.robot_states_published = 0
        self._robot_state = _robot_state()
        self._stop = threading.Event()
        self._load = threading.Thread(target=self._publish_robot_state, daemon=True)

    def _publish_robot_state(self):
        period = 1.0 / ROBOT_STATE_HZ
        published = 0
        start = time.monotonic()
        while not self._stop.is_set():
            self.harness.robot_state_publisher.publish(self._robot_state)
            published += 1
            self.robot_states_published = published
            target = start + published * period
            sleep_s = target - time.monotonic()
            if sleep_s > 0:
                time.sleep(sleep_s)

    def start_robot_state_load(self):
        self._load.start()

    def stop_robot_state_load(self):
        self._stop.set()
        if self._load.is_alive():
            self._load.join(timeout=2.0)

    def engage_vr_source(self):
        """Bring the mux to state=active on the vr source, as the backend does."""
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            self.harness.engaged_publisher.publish(Bool(data=False))
            self.harness.publish_arm(0.0)
            time.sleep(0.02)
            result = self.mux.set_parameters(
                [Parameter("active_source", Parameter.Type.STRING, "vr")]
            )
            if result[0].successful:
                break
        else:
            raise AssertionError("vr source never became selectable")

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            self.harness.publish_arm(0.0)
            time.sleep(0.02)
            if any("state=active" in status for status in self.harness.statuses):
                return
        raise AssertionError(f"mux never went active: {self.harness.statuses[-3:]}")


@pytest.fixture
def mux_fixture():
    real_deserialize = mux_node_module.deserialize_message
    rclpy.init(args=["--ros-args", "-p", f"control_hz:={CONTROL_HZ}"])
    mux = ControlSourceMuxNode()
    harness = _Harness()
    executor = _make_executor()
    executor.add_node(mux)
    executor.add_node(harness)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()

    fixture = _Fixture(mux, harness)

    def counting_deserialize(data, message_type):
        fixture.deserializations += 1
        return real_deserialize(data, message_type)

    mux_node_module.deserialize_message = counting_deserialize
    try:
        yield fixture
    finally:
        mux_node_module.deserialize_message = real_deserialize
        fixture.stop_robot_state_load()
        executor.shutdown(timeout_sec=2.0)
        spin.join(timeout=5.0)
        harness.destroy_node()
        mux.destroy_node()
        rclpy.shutdown()


def test_robot_state_is_sampled_not_deserialized_per_message(mux_fixture):
    """The 1 kHz broadcaster stream must not be converted to Python per message.

    Deserializing every FrankaRobotState (~25 nested messages) cost ~0.9 ms and
    pinned a core; only robot_state_sample_hz samples may be converted.
    """
    sample_hz = float(
        mux_fixture.mux.get_parameter("robot_state_sample_hz").value
    )
    mux_fixture.start_robot_state_load()
    time.sleep(2.0)
    duration_s = 2.0
    deserializations = mux_fixture.deserializations
    published = mux_fixture.robot_states_published
    mux_fixture.stop_robot_state_load()

    assert published > 0.5 * ROBOT_STATE_HZ * duration_s, "load generator too slow"
    assert deserializations <= 1.5 * sample_hz * duration_s
    assert deserializations >= 0.5 * sample_hz * duration_s
    # The HOLD fallback still tracks the robot: the raw take must decode to the
    # same measured joint positions the typed subscription used to deliver.
    assert mux_fixture.mux._core.measured_q == pytest.approx(
        tuple(0.1 * index for index in range(7))
    )


def test_vr_target_is_relayed_within_one_tick_under_robot_state_load(mux_fixture):
    """Relay latency must stay in the low-millisecond/one-tick class.

    control_source_mux is the sole publisher of the follower target topic and
    the joint follower controller demotes the arm on any gap over 0.5 s.
    """
    mux_fixture.start_robot_state_load()
    mux_fixture.engage_vr_source()

    mux_fixture.harness.outputs.clear()
    latencies = []
    for index in range(30):
        first_position = 1.0 + 0.001 * index
        published_at = mux_fixture.harness.now_ns()
        mux_fixture.harness.publish_arm(first_position)
        relayed_at = mux_fixture.harness.wait_for_output(first_position, 1.0)
        assert relayed_at is not None, f"target {index} was never relayed"
        latencies.append((relayed_at - published_at) / 1e9)
        time.sleep(1.0 / 15.0)
    mux_fixture.stop_robot_state_load()

    # An event-driven relay costs half a tick period on average; a CPU-starved
    # one drifts towards whole tick periods and beyond.
    assert min(latencies) >= 0.0
    assert statistics.median(latencies) < 1.5 * TICK_S, f"median: {latencies}"
    assert max(latencies) < 5.0 * TICK_S, f"relay latency spikes: {max(latencies)}"

    stamps = [stamp_ns for stamp_ns, _ in mux_fixture.harness.outputs]
    gaps = [(b - a) / 1e9 for a, b in zip(stamps, stamps[1:])]
    assert max(gaps) < 0.25, f"output gap would trip the 0.5 s watchdog: {max(gaps)}"


def test_robot_state_sample_hz_below_control_hz_is_rejected():
    """Undersampling the HOLD pose below the tick rate is a configuration error."""
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            f"control_hz:={CONTROL_HZ}",
            "-p",
            f"robot_state_sample_hz:={CONTROL_HZ - 1.0}",
        ]
    )
    try:
        with pytest.raises(ValueError, match="robot_state_sample_hz"):
            ControlSourceMuxNode()
    finally:
        rclpy.shutdown()
