"""Task 4 metadata handshake and node-boundary action gate tests."""

import importlib
import importlib.util
import os
import sys
import threading
import types
from types import SimpleNamespace

import numpy as np
import pytest


_ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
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
from franka_policy.transport import ServerMetadata, packb, unpackb  # noqa: E402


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
            "sensor_msgs.msg", Image=object, JointState=object
        ),
        "std_msgs": _module("std_msgs"),
        "std_msgs.msg": _module("std_msgs.msg", Float32=object),
        "geometry_msgs": _module("geometry_msgs"),
        "geometry_msgs.msg": _module(
            "geometry_msgs.msg", PoseStamped=object
        ),
        "std_srvs": _module("std_srvs"),
        "std_srvs.srv": _module("std_srvs.srv", Trigger=object),
        "franka_msgs": _module("franka_msgs"),
        "franka_msgs.msg": _module(
            "franka_msgs.msg", FrankaRobotState=object
        ),
        "franka_ik": _module(
            "franka_ik",
            QPIKSolver=object,
            TeleopMapper=object,
            normalize_euler=lambda value: value,
            pose_to_xyz_euler=lambda *_args: np.zeros(6),
        ),
    }
    for name, module in fake_modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    sys.modules.pop("franka_policy.policy_inference_node", None)
    return importlib.import_module("franka_policy.policy_inference_node")


class _Buffer:
    def __init__(self):
        self.clear_calls = 0

    def clear(self):
        self.clear_calls += 1

    def should_refill(self, _threshold):
        return True


class _Transport:
    def __init__(self, metadata=None, error=None):
        self.metadata_value = metadata
        self.error = error
        self.calls = []

    def metadata(self):
        self.calls.append("metadata")
        if self.error:
            raise self.error
        return self.metadata_value

    def reset(self):
        self.calls.append("reset")

    def close(self):
        self.calls.append("close")

    def predict(self, _obs):
        self.calls.append("predict")
        return np.zeros((1, 10), dtype=np.float32)


def _node(module, metadata=None, error=None, contract_name="droid_ft5"):
    node = module.PolicyInferenceNode.__new__(module.PolicyInferenceNode)
    node._cfg = SimpleNamespace(contract=MODEL_CONTRACTS[contract_name])
    node._transport = _Transport(metadata=metadata, error=error)
    node._buffer = _Buffer()
    node._enabled = True
    node._episode = 4
    node._last_cmd_q = [1.0] * 7
    node._last_cmd_gripper = 0.5
    node._obs_wait_log_count = 9
    node._push_log_count = 9
    node._task = "task"
    node._lock = __import__("threading").Lock()
    node._publication_lock = threading.RLock()
    node._publication_generation = 0
    node._transport_lock = threading.RLock()
    node._transition_lock = threading.RLock()
    node._endpoint = "old"
    node._observation_gate = SimpleNamespace(invalidate=lambda: node._buffer.clear())
    node.get_logger = lambda: SimpleNamespace(info=lambda *_: None)
    return node


def _response():
    return SimpleNamespace(success=None, message="")


def _metadata(contract_name="droid_ft5", state_dim=10, action_dim=10):
    return ServerMetadata(
        protocol_version=1,
        contract_name=contract_name,
        state_dim=state_dim,
        action_dim=action_dim,
        checkpoint_identity="fixture://checkpoint",
    )


def test_start_checks_metadata_before_reset(node_module):
    node = _node(node_module, _metadata())
    response = node._on_start(None, _response())
    assert response.success is True
    assert node._transport.calls == ["metadata", "reset"]
    assert node._enabled is True


def test_start_disengages_before_blocking_metadata_roundtrip(node_module):
    node = _node(node_module, _metadata())

    def metadata():
        assert node._enabled is False
        assert node._buffer.clear_calls == 1
        assert node._last_cmd_q is None
        return _metadata()

    node._transport.metadata = metadata
    assert node._on_start(None, _response()).success is True


@pytest.mark.parametrize(
    "metadata",
    [
        _metadata(contract_name="fr3_station_rot6d10"),
        ServerMetadata(2, "droid_ft5", 10, 10, "fixture://checkpoint"),
        _metadata(state_dim=9),
        _metadata(action_dim=9),
    ],
)
def test_start_fails_closed_on_every_metadata_mismatch(node_module, metadata):
    node = _node(node_module, metadata)
    response = node._on_start(None, _response())
    assert response.success is False
    assert node._transport.calls == ["metadata"]
    assert node._enabled is False
    assert node._buffer.clear_calls == 2
    assert node._last_cmd_q is None
    assert node._last_cmd_gripper is None


def test_same_shape_contracts_are_not_interchangeable(node_module):
    assert MODEL_CONTRACTS["droid_ft5"].action_dim == 10
    assert MODEL_CONTRACTS["fr3_station_rot6d10"].action_dim == 10
    node = _node(
        node_module,
        _metadata(contract_name="fr3_station_rot6d10"),
        contract_name="droid_ft5",
    )
    assert node._on_start(None, _response()).success is False
    assert node._transport.calls == ["metadata"]


def test_start_fails_closed_when_metadata_unavailable(node_module):
    node = _node(node_module, error=TimeoutError("offline"))
    response = node._on_start(None, _response())
    assert response.success is False
    assert node._enabled is False
    assert node._buffer.clear_calls == 2
    assert node._transport.calls == ["metadata"]


@pytest.mark.parametrize(
    "actions",
    [
        np.zeros(10),
        np.zeros((1, 9)),
        np.zeros((1, 11)),
        np.full((1, 10), np.nan),
        np.full((1, 10), np.inf),
        np.zeros((0, 10)),
    ],
)
def test_node_boundary_rejects_bad_action_chunks(node_module, actions):
    with pytest.raises(ValueError):
        node_module.validate_action_chunk(actions, action_dim=10)


def test_node_boundary_accepts_finite_2d_contract_width(node_module):
    actions = np.zeros((3, 10), dtype=np.float64)
    out = node_module.validate_action_chunk(actions, action_dim=10)
    assert out.shape == (3, 10)
    assert out.dtype == np.float32


def _load_server_module():
    path = os.path.join(_ROOT, "gpu_server", "franka_policy_server.py")
    spec = importlib.util.spec_from_file_location("task4_policy_server", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_server_metadata_dispatch_never_predicts():
    server_module = _load_server_module()

    class Backend:
        state_dim = 10
        action_dim = 10

        def __init__(self):
            self.predict_calls = 0

        def predict(self, *_args):
            self.predict_calls += 1
            raise AssertionError("metadata must not predict")

        def reset(self):
            pass

    backend = Backend()
    server = server_module.PolicyServer(
        backend,
        contract_name="droid_ft5",
        checkpoint_identity="fixture://server",
    )
    reply = unpackb(packb(server._dispatch(packb({"kind": "metadata"}))))
    assert reply == {
        "protocol_version": 1,
        "contract_name": "droid_ft5",
        "state_dim": 10,
        "action_dim": 10,
        "checkpoint_identity": "fixture://server",
    }
    assert backend.predict_calls == 0


@pytest.mark.parametrize("message", [None, [], "predict", 7])
def test_server_dispatch_returns_structured_error_for_non_mapping(message):
    server_module = _load_server_module()
    backend = SimpleNamespace(
        state_dim=10,
        action_dim=10,
        reset=lambda: None,
        predict=lambda *_args: np.zeros((1, 10), dtype=np.float32),
    )
    server = server_module.PolicyServer(
        backend, "droid_ft5", "fixture://server"
    )
    reply = server._dispatch(packb(message))
    assert reply["ok"] is False
    assert isinstance(reply["error"], str)


@pytest.mark.parametrize(
    "raw",
    [
        b"\xc1",  # reserved msgpack byte
        packb({}),
        packb({"kind": 3}),
        packb({"kind": "predict"}),
        packb({"kind": "predict", "state": np.zeros(10)}),
    ],
)
def test_server_dispatch_returns_structured_error_for_malformed_requests(raw):
    server_module = _load_server_module()
    backend = SimpleNamespace(
        state_dim=10,
        action_dim=10,
        reset=lambda: None,
        predict=lambda *_args: np.zeros((1, 10), dtype=np.float32),
    )
    server = server_module.PolicyServer(
        backend, "droid_ft5", "fixture://server"
    )
    reply = server._dispatch(raw)
    assert reply["ok"] is False
    assert isinstance(reply["error"], str)


def test_endpoint_swap_during_handshake_cannot_enable_unchecked_transport(
    node_module, monkeypatch
):
    entered = threading.Event()
    release = threading.Event()

    class BlockingTransport(_Transport):
        def metadata(self):
            self.calls.append("metadata")
            entered.set()
            assert release.wait(timeout=2)
            return _metadata()

    old = BlockingTransport()
    new = _Transport(metadata=_metadata())
    node = _node(node_module, _metadata())
    node._transport = old
    monkeypatch.setattr(node, "_make_transport", lambda _endpoint: new)
    start_response = _response()
    start_thread = threading.Thread(
        target=node._on_start, args=(None, start_response)
    )
    start_thread.start()
    assert entered.wait(timeout=2)

    swap_thread = threading.Thread(target=node._set_endpoint, args=("new",))
    swap_thread.start()
    assert swap_thread.is_alive()
    release.set()
    start_thread.join(timeout=2)
    swap_thread.join(timeout=2)

    assert start_response.success is True
    assert old.calls[:2] == ["metadata", "reset"]
    assert old.calls[-1] == "close"
    assert new.calls == []
    assert node._transport is new
    assert node._enabled is False


def test_metadata_reset_and_predict_are_serialized(node_module):
    metadata_entered = threading.Event()
    metadata_release = threading.Event()
    predict_entered = threading.Event()

    class DetectTransport(_Transport):
        def metadata(self):
            self.calls.append("metadata")
            metadata_entered.set()
            assert metadata_release.wait(timeout=2)
            return _metadata()

        def predict(self, _obs):
            self.calls.append("predict")
            predict_entered.set()
            return np.zeros((1, 10), dtype=np.float32)

    node = _node(node_module, _metadata())
    node._transport = DetectTransport()
    start_thread = threading.Thread(
        target=node._on_start, args=(None, _response())
    )
    start_thread.start()
    assert metadata_entered.wait(timeout=2)
    predict_thread = threading.Thread(
        target=node._predict_with_transport, args=(object(),)
    )
    predict_thread.start()
    assert not predict_entered.wait(timeout=0.05)
    metadata_release.set()
    start_thread.join(timeout=2)
    predict_thread.join(timeout=2)
    assert predict_entered.is_set()
    assert node._transport.calls[:3] == ["metadata", "reset", "predict"]
