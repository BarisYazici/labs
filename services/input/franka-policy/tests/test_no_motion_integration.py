"""Baked-image, localhost-only ROS integration coverage for both model contracts.

This module intentionally skips in the host-side pure-Python suite when ROS is
not installed.  The mandatory invocation runs it in the baked franka-policy
image, where it starts only:

* the real ``PolicyInferenceNode``;
* a synthetic ROS sensor/capture node; and
* a localhost websocket server backed by the production DryRunPolicy.

No controller, robot driver, coordinator, camera driver, or gripper driver is
started.  ROS_DOMAIN_ID is kept away from the station's production domain.
"""

from __future__ import annotations

import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np
import pytest


# The station uses domain 100.  Set this before importing rclpy so this harness
# cannot discover a running station even though the prescribed container uses
# host networking for its localhost websocket.
os.environ.setdefault("ROS_DOMAIN_ID", "201")

rclpy = pytest.importorskip(
    "rclpy", reason="mandatory no-motion integration runs in baked ROS image"
)

from franka_msgs.msg import FrankaRobotState  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import Image, JointState  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402
from std_msgs.msg import Float32  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

import franka_policy.policy_inference_node as policy_node_module  # noqa: E402
from franka_policy.action_convert import (  # noqa: E402
    MEASURED_O_T_EE_TO_WRIST_TCP_SITE,
    adapt_action_to_wrist_target,
)
from franka_policy.config import MODEL_CONTRACTS  # noqa: E402
from franka_policy.policy_inference_node import (  # noqa: E402
    PolicyInferenceNode,
    RT_QOS,
)


PRODUCTION_DOMAIN_ID = "100"
SYNTHETIC_Q = np.array([0.0, -0.35, 0.0, -1.8, 0.0, 1.45, 0.7])
SYNTHETIC_KNUCKLE_RAD = 0.93
SYNTHETIC_FK_POSE = np.array([0.21, -0.32, 0.54, 0.31, -0.22, 0.43])
SYNTHETIC_MEASURED_POSE = np.array(
    [0.67, 0.18, 0.29, -0.27, 0.36, -0.41]
)
HOLD_WINDOW_S = 0.72
MIN_HOLDS = 10
FORBIDDEN_NODE_FRAGMENTS = (
    "controller_manager",
    "joint_follower",
    "controller_coordinator",
    "robotiq_gripper",
    "franka_robot",
)


def _free_local_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def _server_code():
    return r"""
import asyncio
import json
import sys
import numpy as np
from franka_policy_server import DryRunPolicy, PolicyServer, _serve

contract_name, port, record_path, mode = sys.argv[1:]

class RecordingDryRunPolicy(DryRunPolicy):
    def predict(self, state, jpegs, task):
        state = np.asarray(state, dtype=np.float32)
        actions = super().predict(state, jpegs, task)
        if mode == "malformed":
            actions = np.zeros((1, 9), dtype=np.float32)
        with open(record_path, "a", encoding="utf-8") as stream:
            stream.write(json.dumps({
                "state": state.tolist(),
                "state_shape": list(state.shape),
                "action": np.asarray(actions).tolist(),
                "action_shape": list(np.asarray(actions).shape),
                "finite": bool(np.all(np.isfinite(actions))),
                "image_roles": sorted(jpegs),
            }) + "\n")
        return actions

backend = RecordingDryRunPolicy(state_dim=10, action_dim=10, chunk=1)
server = PolicyServer(
    backend,
    contract_name=contract_name,
    checkpoint_identity=f"dry-run://{contract_name}",
)
asyncio.run(_serve("127.0.0.1", int(port), server))
"""


class LocalDryRunServer:
    def __init__(self, contract_name, mode="valid"):
        self.contract_name = contract_name
        self.mode = mode
        self.port = _free_local_port()
        self._tmp = tempfile.TemporaryDirectory(
            prefix="franka-policy-no-motion-"
        )
        self.record_path = Path(self._tmp.name) / "requests.jsonl"
        self.process = None

    @property
    def endpoint(self):
        return f"ws://127.0.0.1:{self.port}"

    def __enter__(self):
        env = dict(os.environ)
        gpu_server_path = os.environ.get(
            "FRANKA_POLICY_GPU_SERVER_PATH", "/workspace/gpu_server"
        )
        env["PYTHONPATH"] = os.pathsep.join(
            filter(None, [gpu_server_path, env.get("PYTHONPATH")])
        )
        self.process = subprocess.Popen(
            [
                sys.executable,
                "-c",
                _server_code(),
                self.contract_name,
                str(self.port),
                str(self.record_path),
                self.mode,
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            env=env,
        )
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                output = self.process.stdout.read()
                raise RuntimeError(f"local dry-run server exited:\n{output}")
            try:
                with socket.create_connection(
                    ("127.0.0.1", self.port), timeout=0.1
                ):
                    return self
            except OSError:
                time.sleep(0.05)
        raise RuntimeError("local dry-run server did not bind localhost")

    def records(self):
        if not self.record_path.exists():
            return []
        return [
            json.loads(line)
            for line in self.record_path.read_text(encoding="utf-8").splitlines()
            if line
        ]

    def wait_for_record(self, timeout=8.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            records = self.records()
            if records:
                return records[-1]
            time.sleep(0.02)
        raise AssertionError("dry-run server received no observation")

    def __exit__(self, *_args):
        if self.process is not None:
            self.process.terminate()
            try:
                self.process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=3.0)
        self._tmp.cleanup()


class SyntheticRig(Node):
    """Synthetic inputs plus target capture; contains no hardware interfaces."""

    def __init__(self):
        super().__init__("task6_synthetic_no_motion_rig")
        self.targets = []
        self.gripper_targets = []
        self._lock = threading.Lock()
        self._pub_state = self.create_publisher(
            FrankaRobotState,
            "/fr3/franka_robot_state_broadcaster/robot_state",
            RT_QOS,
        )
        self._pub_gripper = self.create_publisher(
            JointState, "/fr3/follower/gripper/joint_states", RT_QOS
        )
        self._pub_images = {
            role: self.create_publisher(Image, topic, qos_profile_sensor_data)
            for role, topic in {
                "wrist": "/wrist/zed_node/rgb/image_rect_color",
                "exterior_1": "/exterior_1/zed_node/rgb/image_rect_color",
                "exterior_2": "/exterior_2/zed_node/rgb/image_rect_color",
            }.items()
        }
        self.create_subscription(
            JointState,
            "/fr3/follower/vr/joint_states",
            self._capture_target,
            RT_QOS,
        )
        self.create_subscription(
            Float32,
            "/fr3/follower/gripper/gripper_client/target_gripper_width_percent",
            self._capture_gripper,
            10,
        )
        self._start_client = self.create_client(
            Trigger, "/franka_policy/start_policy"
        )
        self._stop_client = self.create_client(
            Trigger, "/franka_policy/stop_policy"
        )
        self.create_timer(0.02, self.publish_feedback)

    def _capture_target(self, msg):
        with self._lock:
            self.targets.append(
                (time.monotonic(), np.asarray(msg.position, dtype=float))
            )

    def _capture_gripper(self, msg):
        with self._lock:
            self.gripper_targets.append((time.monotonic(), float(msg.data)))

    def clear_captures(self):
        with self._lock:
            self.targets.clear()
            self.gripper_targets.clear()

    def snapshot(self):
        with self._lock:
            return list(self.targets), list(self.gripper_targets)

    def publish_feedback(self):
        state = FrankaRobotState()
        state.measured_joint_state.position = SYNTHETIC_Q.tolist()
        state.measured_joint_state.velocity = np.zeros(7).tolist()
        state.o_t_ee.pose.position.x = float(SYNTHETIC_MEASURED_POSE[0])
        state.o_t_ee.pose.position.y = float(SYNTHETIC_MEASURED_POSE[1])
        state.o_t_ee.pose.position.z = float(SYNTHETIC_MEASURED_POSE[2])
        measured_quat = Rotation.from_euler(
            "xyz", SYNTHETIC_MEASURED_POSE[3:]
        ).as_quat()
        state.o_t_ee.pose.orientation.x = float(measured_quat[0])
        state.o_t_ee.pose.orientation.y = float(measured_quat[1])
        state.o_t_ee.pose.orientation.z = float(measured_quat[2])
        state.o_t_ee.pose.orientation.w = float(measured_quat[3])
        self._pub_state.publish(state)

        gripper = JointState()
        gripper.position = [SYNTHETIC_KNUCKLE_RAD]
        self._pub_gripper.publish(gripper)

        pixels = np.arange(12 * 16 * 3, dtype=np.uint8).reshape(12, 16, 3)
        for offset, publisher in enumerate(self._pub_images.values()):
            image = Image()
            image.height = 12
            image.width = 16
            image.encoding = "rgb8"
            image.step = 16 * 3
            image.data = np.roll(pixels, offset, axis=2).tobytes()
            publisher.publish(image)

    def call(self, client, timeout=8.0):
        assert client.wait_for_service(timeout_sec=timeout)
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not future.done():
            time.sleep(0.01)
        assert future.done(), "policy service call timed out"
        return future.result()

    def start_policy(self):
        return self.call(self._start_client)

    def stop_policy(self):
        return self.call(self._stop_client)


class RunningHarness:
    def __init__(self, profile, endpoint):
        assert os.environ["ROS_DOMAIN_ID"] != PRODUCTION_DOMAIN_ID
        rclpy.init(
            args=[
                "--ros-args",
                "-p",
                f"profile:={profile}",
                "-p",
                f"endpoint:={endpoint}",
                "-p",
                "control_hz:=25.0",
                "-p",
                "image_size:=[12,16]",
                "-p",
                "max_image_age_s:=1.0",
            ]
        )
        self.policy = PolicyInferenceNode()
        # Feed a deterministic FK result that is deliberately different from
        # measured O_T_EE. The production state callback and observation/transport
        # path remain intact; only the kinematic sensor value is controlled.
        self.policy._fk.forward_kinematics = lambda _q: (
            SYNTHETIC_FK_POSE[:3].copy(),
            SYNTHETIC_FK_POSE[3:].copy(),
        )
        self.rig = SyntheticRig()
        self.executor = MultiThreadedExecutor(num_threads=6)
        self.executor.add_node(self.policy)
        self.executor.add_node(self.rig)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            if self.policy._have_state and self.policy._have_gripper:
                break
            time.sleep(0.02)
        assert self.policy._have_state and self.policy._have_gripper
        self.assert_no_hardware_nodes()

    def assert_no_hardware_nodes(self):
        discovered = [
            f"{namespace}/{name}".lower()
            for name, namespace in self.rig.get_node_names_and_namespaces()
        ]
        assert len(discovered) == 2, discovered
        assert not any(
            fragment in node_name
            for node_name in discovered
            for fragment in FORBIDDEN_NODE_FRAGMENTS
        ), discovered

    def close(self):
        self.policy.shutdown()
        self.executor.shutdown(timeout_sec=3.0)
        self.thread.join(timeout=3.0)
        self.executor.remove_node(self.policy)
        self.executor.remove_node(self.rig)
        self.policy.destroy_node()
        self.rig.destroy_node()
        rclpy.shutdown()


def _assert_continuous_measured_hold(rig, started_at):
    time.sleep(HOLD_WINDOW_S)
    targets, gripper_targets = rig.snapshot()
    targets = [(stamp, q) for stamp, q in targets if stamp >= started_at]
    assert targets, "no follower target publications captured"
    assert targets[-1][0] - targets[0][0] > 0.5
    assert len(targets) >= MIN_HOLDS
    for _, q_target in targets:
        assert q_target.shape == (7,)
        assert np.all(np.isfinite(q_target))
        np.testing.assert_allclose(q_target, SYNTHETIC_Q, atol=1e-9)
    assert not gripper_targets, "rejection/HOLD path published a gripper command"


@pytest.mark.parametrize("profile", ["droid_ft5", "fr3_station_rot6d10"])
def test_local_dry_run_contract_observation_action_and_stopped_hold(
    profile, monkeypatch
):
    captured_wrist_targets = []
    original_action_to_q_target = policy_node_module.action_to_q_target

    def capture_wrist_target(wrist_target, *args, **kwargs):
        captured_wrist_targets.append(np.asarray(wrist_target).copy())
        return original_action_to_q_target(wrist_target, *args, **kwargs)

    monkeypatch.setattr(
        policy_node_module, "action_to_q_target", capture_wrist_target
    )
    with LocalDryRunServer(profile) as server:
        harness = RunningHarness(profile, server.endpoint)
        try:
            # Stopped policy must feed measured-q HOLD continuously beyond the
            # follower's 0.5 s watchdog, with no gripper command.
            harness.rig.clear_captures()
            hold_started = time.monotonic()
            _assert_continuous_measured_hold(harness.rig, hold_started)

            harness.rig.clear_captures()
            response = harness.rig.start_policy()
            assert response.success, response.message
            record = server.wait_for_record()
            assert record["state_shape"] == [10]
            assert record["action_shape"] == [1, 10]
            assert record["finite"] is True
            assert record["image_roles"] == [
                "exterior_1",
                "exterior_2",
                "wrist",
            ]

            deadline = time.monotonic() + 8.0
            while time.monotonic() < deadline and not captured_wrist_targets:
                time.sleep(0.02)
            assert captured_wrist_targets, "valid action never reached IK boundary"

            # Independent wire-state oracle: no production observation/state
            # builder is called. Compute expected rot6d directly with SciPy and
            # gripper semantics with explicit arithmetic.
            wire_state = np.asarray(record["state"])
            assert not np.allclose(
                SYNTHETIC_FK_POSE, SYNTHETIC_MEASURED_POSE
            )
            selected_pose = (
                SYNTHETIC_FK_POSE
                if profile == "droid_ft5"
                else SYNTHETIC_MEASURED_POSE
            )
            expected_rotation = Rotation.from_euler(
                "xyz", selected_pose[3:]
            ).as_matrix()
            expected_rot6d = np.concatenate(
                [expected_rotation[:, 0], expected_rotation[:, 1]]
            )
            expected_gripper = (
                float(np.clip(SYNTHETIC_KNUCKLE_RAD / 0.8, 0.0, 1.0))
                if profile == "droid_ft5"
                else SYNTHETIC_KNUCKLE_RAD
            )
            np.testing.assert_allclose(
                wire_state[:3], selected_pose[:3], atol=1e-6
            )
            np.testing.assert_allclose(
                wire_state[3:9], expected_rot6d, atol=1e-6
            )
            assert wire_state[9] == pytest.approx(expected_gripper, abs=1e-6)

            action = np.asarray(record["action"][0])
            expected_wrist, _ = adapt_action_to_wrist_target(
                MODEL_CONTRACTS[profile], action
            )
            np.testing.assert_allclose(
                captured_wrist_targets[0], expected_wrist, atol=1e-7
            )
            model_target = np.eye(4)
            model_target[:3, 3] = action[:3]
            from franka_policy.rot6d import rot6d_to_matrix

            model_target[:3, :3] = rot6d_to_matrix(action[3:9])
            model_target[2, 3] += MODEL_CONTRACTS[profile].ee_z_offset_m
            if profile == "droid_ft5":
                np.testing.assert_allclose(
                    captured_wrist_targets[0], model_target, atol=1e-7
                )
            else:
                np.testing.assert_allclose(
                    captured_wrist_targets[0],
                    model_target @ MEASURED_O_T_EE_TO_WRIST_TCP_SITE,
                    atol=1e-7,
                )
                assert not np.allclose(captured_wrist_targets[0], model_target)
            harness.assert_no_hardware_nodes()
        finally:
            harness.close()


def test_metadata_mismatch_continuously_holds_measured_q():
    with LocalDryRunServer("fr3_station_rot6d10") as server:
        harness = RunningHarness("droid_ft5", server.endpoint)
        try:
            harness.rig.clear_captures()
            response = harness.rig.start_policy()
            assert not response.success
            assert "contract_name" in response.message
            hold_started = time.monotonic()
            _assert_continuous_measured_hold(harness.rig, hold_started)
            assert server.records() == [], "mismatch must reject before predict"
            harness.assert_no_hardware_nodes()
        finally:
            harness.close()


def test_malformed_action_continuously_holds_without_gripper_command():
    with LocalDryRunServer("droid_ft5", mode="malformed") as server:
        harness = RunningHarness("droid_ft5", server.endpoint)
        try:
            harness.rig.clear_captures()
            response = harness.rig.start_policy()
            assert response.success, response.message
            record = server.wait_for_record()
            assert record["action_shape"] == [1, 9]
            hold_started = time.monotonic()
            _assert_continuous_measured_hold(harness.rig, hold_started)
            harness.assert_no_hardware_nodes()
        finally:
            harness.close()
