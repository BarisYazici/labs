"""Mocked control-tick coverage for the Task 3 action adapter."""

import importlib
import os
import sys
import threading
import types
from types import SimpleNamespace

import numpy as np
import pytest


_ROOT = os.path.normpath(
    os.path.join(os.path.dirname(os.path.realpath(__file__)), "..")
)
_SRC = os.path.join(_ROOT, "src")
_FRANKA_IK_SRC = os.path.normpath(
    os.path.join(_ROOT, "..", "..", "libs", "franka_ik", "src")
)
_ROBOTIQ_SRC = os.path.normpath(
    os.path.join(_ROOT, "..", "..", "libs", "robotiq_conventions", "src")
)
for path in (_SRC, _FRANKA_IK_SRC, _ROBOTIQ_SRC):
    if path not in sys.path:
        sys.path.insert(0, path)

from franka_policy.config import MODEL_CONTRACTS  # noqa: E402
from franka_policy.rot6d import euler_xyz_to_rot6d  # noqa: E402


class _Header:
    def __init__(self):
        self.stamp = None
        self.frame_id = ""


class _JointState:
    def __init__(self):
        self.header = _Header()
        self.position = []


class _Float32:
    def __init__(self, data=0.0):
        self.data = data


class _PoseStamped:
    def __init__(self):
        self.header = _Header()
        self.pose = SimpleNamespace(
            position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        )


class _Observation:
    def __init__(self, state, jpegs=None, task=""):
        self.state = state
        self.jpegs = {} if jpegs is None else jpegs
        self.task = task


def _module(name, **attrs):
    module = types.ModuleType(name)
    for key, value in attrs.items():
        setattr(module, key, value)
    return module


@pytest.fixture
def node_module(monkeypatch):
    class _QoSProfile:
        def __init__(self, **kwargs):
            self.__dict__.update(kwargs)

    qos_enum = SimpleNamespace(BEST_EFFORT=1, KEEP_LAST=1, VOLATILE=1)
    fake_modules = {
        "rclpy": _module("rclpy"),
        "rclpy.node": _module("rclpy.node", Node=object),
        "rclpy.executors": _module(
            "rclpy.executors", MultiThreadedExecutor=object
        ),
        "rclpy.callback_groups": _module(
            "rclpy.callback_groups",
            MutuallyExclusiveCallbackGroup=object,
            ReentrantCallbackGroup=object,
        ),
        "rclpy.qos": _module(
            "rclpy.qos",
            QoSProfile=_QoSProfile,
            ReliabilityPolicy=qos_enum,
            HistoryPolicy=qos_enum,
            DurabilityPolicy=qos_enum,
            qos_profile_sensor_data=object(),
        ),
        "sensor_msgs": _module("sensor_msgs"),
        "sensor_msgs.msg": _module(
            "sensor_msgs.msg", Image=object, JointState=_JointState
        ),
        "std_msgs": _module("std_msgs"),
        "std_msgs.msg": _module("std_msgs.msg", Float32=_Float32),
        "geometry_msgs": _module("geometry_msgs"),
        "geometry_msgs.msg": _module(
            "geometry_msgs.msg", PoseStamped=_PoseStamped
        ),
        "std_srvs": _module("std_srvs"),
        "std_srvs.srv": _module("std_srvs.srv", Trigger=object),
        "franka_msgs": _module("franka_msgs"),
        "franka_msgs.msg": _module(
            "franka_msgs.msg", FrankaRobotState=object
        ),
        "franka_policy.transport": _module(
            "franka_policy.transport",
            Observation=_Observation,
            WebsocketMsgpackClient=object,
            FakeTransport=object,
        ),
    }
    for name, module in fake_modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    sys.modules.pop("franka_policy.policy_inference_node", None)
    return importlib.import_module("franka_policy.policy_inference_node")


class _Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class _Gate:
    def __init__(self, current=True):
        self.current = current
        self.invalidations = 0

    def invalidate(self):
        self.invalidations += 1

    def snapshot_epoch(self):
        return self.invalidations

    def mark_valid(self, epoch):
        return epoch == self.invalidations

    def pop_if_valid(self, enabled):
        return None, None, bool(enabled and self.current)

    def run_if_current(self, _epoch, callback):
        if self.current:
            callback()
            return True
        return False


class _Logger:
    def __init__(self):
        self.warnings = []
        self.infos = []

    def warning(self, message):
        self.warnings.append(message)

    def info(self, message):
        self.infos.append(message)


def _action10(xyz=(0.4, -0.1, 0.3), rpy=(0.2, -0.3, 0.4), grip=0.8):
    return np.concatenate([xyz, euler_xyz_to_rot6d(rpy), [grip]])


def _robot_state():
    return {
        "cartesian_position": np.array([0.45, -0.05, 0.25, 0.1, -0.2, 0.3]),
        "joint_positions": np.arange(7, dtype=float) / 10.0,
        "joint_velocities": np.zeros(7),
        "measured_knuckle_rad": 0.4,
    }


def _make_node(module, gate_current=True):
    node = module.PolicyInferenceNode.__new__(module.PolicyInferenceNode)
    node._cfg = SimpleNamespace(
        contract=MODEL_CONTRACTS["fr3_station_rot6d10"],
        gripper_max_delta=0.25,
        gripper_invert=True,
        max_state_age_s=0.5,
        max_gripper_age_s=0.5,
        max_image_age_s=0.5,
        image_size=(8, 8),
        jpeg_quality=90,
        camera_topics={"wrist": "", "exterior_1": "", "exterior_2": ""},
        output_mode="joint_target",
    )
    node._ik = SimpleNamespace(max_lin_delta=0.075, max_rot_delta=0.15)
    node._mapper = object()
    node._enabled = True
    node._publication_lock = threading.RLock()
    node._publication_generation = 0
    node._transport_lock = threading.RLock()
    node._transition_lock = threading.RLock()
    node._lock = threading.Lock()
    node._episode = 0
    node._buffer = SimpleNamespace(clear=lambda: None)
    node._last_cmd_q = None
    node._last_cmd_gripper = None
    node._cart = np.zeros(6)
    node._cart_meas = np.zeros(6)
    node._wrench = np.zeros(6)
    node._q = np.zeros(7)
    node._dq = np.zeros(7)
    node._safe_q = None
    node._safe_wrist_pose = None
    node._gripper_knuckle_rad = 0.0
    node._have_state = False
    node._have_gripper = False
    node._state_ts = None
    node._gripper_ts = None
    node._images = {}
    node._image_ts = {}
    node._task = "task"
    node._stale_feedback_active = set()
    node._rate_limit_log_times = {}
    node._stale_camera_active = False
    node._last_stale_warn_t = 0.0
    node._pub_control = _Publisher()
    node._pub_pose = _Publisher()
    node._pub_grip = _Publisher()
    node._observation_gate = _Gate(current=gate_current)
    node._base_frame = "fr3_link0"
    node._record_tick = lambda **_kwargs: None
    node._logger = _Logger()
    node.get_logger = lambda: node._logger
    return node


def _pose_xyz(message):
    return np.array([
        message.pose.position.x,
        message.pose.position.y,
        message.pose.position.z,
    ])


def _pose_quat(message):
    return np.array([
        message.pose.orientation.x,
        message.pose.orientation.y,
        message.pose.orientation.z,
        message.pose.orientation.w,
    ])


def _robot_message(q=None, dq=None):
    q = list(np.arange(7, dtype=float) / 10.0 if q is None else q)
    dq = list(np.zeros(7) if dq is None else dq)
    return SimpleNamespace(
        measured_joint_state=SimpleNamespace(position=q, velocity=dq),
        o_t_ee=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=0.4, y=-0.1, z=0.3),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            )
        ),
        k_f_ext_hat_k=SimpleNamespace(
            wrench=SimpleNamespace(
                force=SimpleNamespace(x=0.1, y=0.2, z=0.3),
                torque=SimpleNamespace(x=0.01, y=0.02, z=0.03),
            )
        ),
    )


@pytest.mark.parametrize("mode", ["joint", "cartesian"])
def test_live_valid_action_publishes_adapted_target_and_gripper(
    node_module, monkeypatch, mode
):
    node = _make_node(node_module)
    robot_state = _robot_state()
    action = _action10()
    expected_wrist, _ = node_module.adapt_action_to_wrist_target(
        node._cfg.contract, action
    )
    captured = {}

    def fake_action_to_q_target(wrist_target, *_args, **_kwargs):
        captured["wrist_target"] = wrist_target.copy()
        return {
            "q_target": np.full(7, 0.25),
            "gripper_width_pct": 0.3,
            "target_cartesian": robot_state["cartesian_position"],
        }

    monkeypatch.setattr(
        node_module, "action_to_q_target", fake_action_to_q_target
    )
    if mode == "joint":
        node._tick_joint("stamp", robot_state, action, 1, True)
        np.testing.assert_allclose(captured["wrist_target"], expected_wrist)
        np.testing.assert_allclose(
            node._pub_control.messages[-1].position, np.full(7, 0.25)
        )
    else:
        node._tick_cartesian("stamp", robot_state, action, 1, True)
        np.testing.assert_allclose(
            _pose_xyz(node._pub_pose.messages[-1]), expected_wrist[:3, 3]
        )
    assert len(node._pub_grip.messages) == 1


@pytest.mark.parametrize("mode", ["joint", "cartesian"])
def test_malformed_action_holds_without_gripper_command(node_module, mode):
    node = _make_node(node_module)
    robot_state = _robot_state()
    malformed = np.zeros(9)

    if mode == "joint":
        node._tick_joint("stamp", robot_state, malformed, 1, True)
        np.testing.assert_allclose(
            node._pub_control.messages[-1].position,
            robot_state["joint_positions"],
        )
    else:
        node._tick_cartesian("stamp", robot_state, malformed, 1, True)
        np.testing.assert_allclose(
            _pose_xyz(node._pub_pose.messages[-1]),
            robot_state["cartesian_position"][:3],
        )
    assert not node._pub_grip.messages


@pytest.mark.parametrize("mode", ["joint", "cartesian"])
@pytest.mark.parametrize("reason", ["stale_epoch", "invalid_feedback"])
def test_stale_epoch_or_invalid_feedback_holds_without_gripper(
    node_module, monkeypatch, mode, reason
):
    node = _make_node(node_module, gate_current=(reason != "stale_epoch"))
    robot_state = _robot_state()
    action = None if reason == "invalid_feedback" else _action10()

    monkeypatch.setattr(
        node_module,
        "action_to_q_target",
        lambda *_args, **_kwargs: {
            "q_target": np.full(7, 0.9),
            "gripper_width_pct": 0.1,
            "target_cartesian": robot_state["cartesian_position"],
        },
    )
    if mode == "joint":
        node._tick_joint(
            "stamp", robot_state, action, 1, reason != "invalid_feedback"
        )
        np.testing.assert_allclose(
            node._pub_control.messages[-1].position,
            robot_state["joint_positions"],
        )
    else:
        node._tick_cartesian(
            "stamp", robot_state, action, 1, reason != "invalid_feedback"
        )
        np.testing.assert_allclose(
            _pose_xyz(node._pub_pose.messages[-1]),
            robot_state["cartesian_position"][:3],
        )
    assert not node._pub_grip.messages


@pytest.mark.parametrize("mode", ["joint", "cartesian"])
@pytest.mark.parametrize("transition", ["stop", "start"])
def test_popped_action_is_blocked_by_stop_or_start_generation(
    node_module, monkeypatch, mode, transition
):
    node = _make_node(node_module)
    node._cfg.output_mode = mode
    node._task = "task"
    node._obs_wait_log_count = 0
    node._push_log_count = 0
    node._transport = SimpleNamespace(
        metadata=lambda: SimpleNamespace(
            protocol_version=1,
            contract_name=node._cfg.contract.name,
            state_dim=node._cfg.contract.state_dim,
            action_dim=node._cfg.contract.action_dim,
        ),
        reset=lambda: None,
    )
    entered = threading.Event()
    release = threading.Event()
    original_adapt = node_module.adapt_action_to_wrist_target

    def blocking_adapt(*args, **kwargs):
        entered.set()
        assert release.wait(timeout=2)
        return original_adapt(*args, **kwargs)

    monkeypatch.setattr(
        node_module, "adapt_action_to_wrist_target", blocking_adapt
    )
    monkeypatch.setattr(
        node_module,
        "action_to_q_target",
        lambda *_args, **_kwargs: {
            "q_target": np.full(7, 0.25),
            "gripper_width_pct": 0.3,
            "target_cartesian": _robot_state()["cartesian_position"],
        },
    )

    kwargs = (
        ("stamp", _robot_state(), _action10(), 1, True, 0)
    )
    tick = node._tick_joint if mode == "joint" else node._tick_cartesian
    tick_thread = threading.Thread(target=tick, args=kwargs)
    tick_thread.start()
    assert entered.wait(timeout=2)
    response = SimpleNamespace(success=None, message="")
    if transition == "stop":
        node._on_stop(None, response)
    else:
        node._on_start(None, response)
    assert response.success is True
    release.set()
    tick_thread.join(timeout=2)
    assert not tick_thread.is_alive()

    assert not node._pub_grip.messages
    if mode == "joint":
        assert len(node._pub_control.messages) == 1
        np.testing.assert_allclose(
            node._pub_control.messages[0].position,
            _robot_state()["joint_positions"],
        )
    else:
        assert len(node._pub_pose.messages) == 1
        np.testing.assert_allclose(
            _pose_xyz(node._pub_pose.messages[0]),
            _robot_state()["cartesian_position"][:3],
        )


@pytest.mark.parametrize(
    "field,value",
    [
        ("q", [0.0] * 6),
        ("dq", [0.0] * 8),
        ("q", [0.0] * 6 + [np.nan]),
        ("dq", [0.0] * 6 + [np.inf]),
    ],
)
def test_invalid_robot_feedback_preserves_last_finite_safe_q(
    node_module, field, value
):
    node = _make_node(node_module)
    node._fk = SimpleNamespace(
        forward_kinematics=lambda _q: (np.array([0.4, -0.1, 0.3]), np.zeros(3))
    )
    valid = _robot_message()
    node._on_state(valid)
    safe = node._safe_q.copy()
    safe_pose = node._safe_wrist_pose.copy()

    kwargs = {field: value}
    node._on_state(_robot_message(**kwargs))

    assert node._have_state is False
    np.testing.assert_array_equal(node._safe_q, safe)
    np.testing.assert_array_equal(node._safe_wrist_pose, safe_pose)
    assert node._observation_gate.invalidations >= 1


@pytest.mark.parametrize(
    "component",
    [
        "malformed_position",
        "position_nan",
        "quaternion_inf",
        "malformed_wrench",
        "wrench_nan",
    ],
)
def test_malformed_pose_or_wrench_is_rejected_before_conversion(
    node_module, component
):
    node = _make_node(node_module)
    node._safe_q = np.arange(7, dtype=float)
    node._safe_wrist_pose = np.arange(7, dtype=float) / 10.0
    node._fk = SimpleNamespace(
        forward_kinematics=lambda _q: pytest.fail("FK must not run")
    )
    msg = _robot_message()
    if component == "malformed_position":
        msg.o_t_ee.pose.position.x = [0.1, 0.2]
    elif component == "position_nan":
        msg.o_t_ee.pose.position.y = np.nan
    elif component == "quaternion_inf":
        msg.o_t_ee.pose.orientation.w = np.inf
    elif component == "malformed_wrench":
        msg.k_f_ext_hat_k.wrench.force.x = [0.1, 0.2]
    else:
        msg.k_f_ext_hat_k.wrench.torque.z = np.nan

    node._on_state(msg)

    assert node._have_state is False
    np.testing.assert_array_equal(node._safe_q, np.arange(7, dtype=float))
    np.testing.assert_array_equal(
        node._safe_wrist_pose, np.arange(7, dtype=float) / 10.0
    )
    assert node._observation_gate.invalidations == 1


@pytest.mark.parametrize("conversion", ["fk", "pose"])
def test_robot_pose_conversion_exception_invalidates_without_overwrite(
    node_module, monkeypatch, conversion
):
    node = _make_node(node_module)
    node._safe_q = np.arange(7, dtype=float)
    node._safe_wrist_pose = np.arange(7, dtype=float) / 10.0
    if conversion == "fk":
        node._fk = SimpleNamespace(
            forward_kinematics=lambda _q: (_ for _ in ()).throw(RuntimeError("fk"))
        )
    else:
        node._fk = SimpleNamespace(
            forward_kinematics=lambda _q: (np.zeros(3), np.zeros(3))
        )
        monkeypatch.setattr(
            node_module,
            "pose_to_xyz_euler",
            lambda *_args: (_ for _ in ()).throw(RuntimeError("pose")),
        )

    node._on_state(_robot_message())

    assert node._have_state is False
    np.testing.assert_array_equal(node._safe_q, np.arange(7, dtype=float))
    np.testing.assert_array_equal(
        node._safe_wrist_pose, np.arange(7, dtype=float) / 10.0
    )
    assert node._observation_gate.invalidations == 1


def test_invalid_gripper_feedback_invalidates_actions(node_module):
    node = _make_node(node_module)
    node._have_gripper = True
    node._gripper_ts = 1.0

    node._on_gripper(SimpleNamespace(position=[np.nan]))

    assert node._have_gripper is False
    assert node._gripper_ts is None
    assert node._observation_gate.invalidations == 1


def test_stale_feedback_rejects_observation_then_recovers(
    node_module, monkeypatch
):
    node = _make_node(node_module)
    clock = {"now": 10.0}
    monkeypatch.setattr(node_module.time, "monotonic", lambda: clock["now"])
    monkeypatch.setattr(node_module, "encode_jpegs", lambda *_args: {"ok": b"jpeg"})
    node._have_state = node._have_gripper = True
    node._state_ts = node._gripper_ts = 9.0
    node._cart = node._cart_meas = np.zeros(6)
    node._images = {role: np.zeros((1, 1, 3), dtype=np.uint8)
                    for role in node._cfg.camera_topics}
    node._image_ts = {role: 10.0 for role in node._cfg.camera_topics}

    assert node._build_observation() is None
    assert node._observation_gate.invalidations == 1
    assert node._stale_feedback_active == {"robot state", "gripper"}

    node._state_ts = node._gripper_ts = clock["now"]
    observation = node._build_observation()
    assert observation is not None
    assert observation.state.shape == (10,)
    assert node._stale_feedback_active == set()
    assert node._logger.infos == ["robot and gripper feedback fresh again"]


@pytest.mark.parametrize("output_mode", ["joint_target", "cartesian_pose"])
def test_stale_feedback_continues_mode_appropriate_hold_past_watchdog(
    node_module, monkeypatch, output_mode
):
    node = _make_node(node_module)
    node._cfg.output_mode = output_mode
    node._safe_q = np.arange(7, dtype=float) / 10.0
    node._safe_wrist_pose = np.array(
        [0.45, -0.05, 0.25, 0.0, 0.0, 0.0, 1.0]
    )
    node._have_state = node._have_gripper = True
    node._state_ts = node._gripper_ts = 0.0
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: "stamp")
    )
    clock = {"now": 0.6}
    monkeypatch.setattr(node_module.time, "monotonic", lambda: clock["now"])

    for _ in range(10):
        node._on_tick()
        clock["now"] += 0.07

    assert not node._pub_grip.messages
    if output_mode == "joint_target":
        assert len(node._pub_control.messages) == 10
        assert not node._pub_pose.messages
        for message in node._pub_control.messages:
            np.testing.assert_array_equal(message.position, node._safe_q)
            assert np.all(np.isfinite(message.position))
    else:
        assert len(node._pub_pose.messages) == 10
        assert not node._pub_control.messages
        for message in node._pub_pose.messages:
            np.testing.assert_array_equal(
                _pose_xyz(message), node._safe_wrist_pose[:3]
            )
            np.testing.assert_array_equal(
                _pose_quat(message), node._safe_wrist_pose[3:]
            )
            assert np.all(np.isfinite(np.concatenate([
                _pose_xyz(message), _pose_quat(message)
            ])))


@pytest.mark.parametrize("output_mode", ["joint_target", "cartesian_pose"])
def test_no_finite_state_never_publishes_fabricated_hold(
    node_module, output_mode
):
    node = _make_node(node_module)
    node._cfg.output_mode = output_mode
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: "stamp")
    )

    node._on_tick()
    node._on_tick()

    assert node._pub_control.messages == []
    assert node._pub_pose.messages == []
    assert node._pub_grip.messages == []
    assert len(node._logger.warnings) == 1


@pytest.mark.parametrize("output_mode", ["joint_target", "cartesian_pose"])
@pytest.mark.parametrize("invalid_feedback", ["robot", "gripper"])
def test_invalid_feedback_holds_then_recovers_in_same_output_mode(
    node_module, monkeypatch, output_mode, invalid_feedback
):
    node = _make_node(node_module)
    node._cfg.output_mode = output_mode
    clock = {"now": 10.0}
    monkeypatch.setattr(node_module.time, "monotonic", lambda: clock["now"])
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: "stamp")
    )
    node._fk = SimpleNamespace(
        forward_kinematics=lambda _q: (
            np.array([0.45, -0.05, 0.25]),
            np.array([0.1, -0.2, 0.3]),
        )
    )
    valid_robot = _robot_message()
    valid_gripper = SimpleNamespace(position=[0.4])
    node._on_state(valid_robot)
    node._on_gripper(valid_gripper)
    safe_q = node._safe_q.copy()
    safe_pose = node._safe_wrist_pose.copy()

    if invalid_feedback == "robot":
        node._on_state(_robot_message(q=[0.0] * 6))
    else:
        node._on_gripper(SimpleNamespace(position=[np.nan]))
    node._on_tick()

    if output_mode == "joint_target":
        assert len(node._pub_control.messages) == 1
        assert not node._pub_pose.messages
        np.testing.assert_array_equal(node._pub_control.messages[-1].position, safe_q)
    else:
        assert len(node._pub_pose.messages) == 1
        assert not node._pub_control.messages
        np.testing.assert_allclose(_pose_xyz(node._pub_pose.messages[-1]), safe_pose[:3])
        np.testing.assert_allclose(_pose_quat(node._pub_pose.messages[-1]), safe_pose[3:])
    assert not node._pub_grip.messages

    if invalid_feedback == "robot":
        node._on_state(valid_robot)
    else:
        node._on_gripper(valid_gripper)
    node._on_tick()

    if output_mode == "joint_target":
        assert len(node._pub_control.messages) == 2
        np.testing.assert_array_equal(node._pub_control.messages[-1].position, safe_q)
    else:
        assert len(node._pub_pose.messages) == 2
        np.testing.assert_allclose(_pose_xyz(node._pub_pose.messages[-1]), safe_pose[:3])
        np.testing.assert_allclose(_pose_quat(node._pub_pose.messages[-1]), safe_pose[3:])
    assert not node._pub_grip.messages
