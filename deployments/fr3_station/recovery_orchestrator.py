#!/usr/bin/env python3
"""FR3 hardware+controller recovery orchestrator.

When a reflex/communication error trips the robot, franka_hardware's read cycle
errors and the controller_manager DEACTIVATES the hardware component -> all
controllers fall inactive and robot_state stops. Recovering needs TWO ordered
steps that must be orchestrated together:

  1. drive the hardware component back to ACTIVE via the lifecycle state machine
     (set_hardware_component_state) -> franka_hardware.on_activate() calls
     libfranka automaticErrorRecovery() and reconnects the interfaces;
  2. re-activate the controllers (switch_controller) once the interfaces exist.

Design notes:
- Detection is EVENT-DRIVEN: we subscribe to robot_state (BEST_EFFORT) and watch
  its liveness. We do NOT poll list_controllers in a hot loop -- that high-rate
  service polling is what RT-starved the old controller-coordinator and dropped
  teleop. Service calls happen ONLY on an actual failure.
- The monitor runs in its own thread and makes SYNCHRONOUS service calls while a
  MultiThreadedExecutor spins the subscription on another thread.
- Recovery is rate-limited with backoff so a persistent fault can't spam the CM.
"""
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from franka_msgs.msg import FrankaRobotState
from controller_manager_msgs.srv import (
    SetHardwareComponentState,
    SwitchController,
    ListControllers,
)
from lifecycle_msgs.msg import State as LifecycleState

BE = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST, depth=1,
                durability=DurabilityPolicy.VOLATILE)


class RecoveryOrchestrator(Node):
    def __init__(self):
        super().__init__("recovery_orchestrator")
        self.declare_parameter("namespace", "fr3")
        self.declare_parameter("hardware_component", "fr3_FrankaHardwareInterface")
        # The controller set to keep active (order matters: broadcasters first).
        self.declare_parameter("controllers", [
            "franka_robot_state_broadcaster",
            "joint_state_broadcaster",
            "joint_follower_controller",
        ])
        self.declare_parameter("stale_timeout", 1.5)   # s without robot_state => hw down
        self.declare_parameter("check_period", 0.5)     # s monitor tick (LOW rate)
        self.declare_parameter("recover_backoff", 5.0)  # s min between recovery attempts

        ns = self.get_parameter("namespace").value
        self._hw = self.get_parameter("hardware_component").value
        self._controllers = list(self.get_parameter("controllers").value)
        self._stale = float(self.get_parameter("stale_timeout").value)
        self._period = float(self.get_parameter("check_period").value)
        self._backoff = float(self.get_parameter("recover_backoff").value)

        self._cbg = ReentrantCallbackGroup()
        self._last_state = 0.0
        self._seen_state = False
        self._last_recover = 0.0
        self._lock = threading.Lock()

        cm = f"/{ns}/controller_manager"
        self.create_subscription(FrankaRobotState,
                                 f"/{ns}/franka_robot_state_broadcaster/robot_state",
                                 self._on_state, BE, callback_group=self._cbg)
        self._set_hw = self.create_client(SetHardwareComponentState,
                                          f"{cm}/set_hardware_component_state",
                                          callback_group=self._cbg)
        self._switch = self.create_client(SwitchController,
                                          f"{cm}/switch_controller",
                                          callback_group=self._cbg)
        self._list = self.create_client(ListControllers, f"{cm}/list_controllers",
                                        callback_group=self._cbg)

        self._stop = False
        self._mon = threading.Thread(target=self._monitor, daemon=True)
        self._mon.start()
        self.get_logger().info(
            f"recovery_orchestrator watching {ns}/.../robot_state "
            f"(stale>{self._stale}s -> recover hw '{self._hw}' + {self._controllers})")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_state(self, _msg):
        with self._lock:
            self._last_state = self._now()
            self._seen_state = True

    def _monitor(self):
        # Wait for first state so we don't "recover" before the system is up.
        while not self._stop:
            time.sleep(self._period)
            with self._lock:
                seen = self._seen_state
                age = self._now() - self._last_state
            if not seen:
                continue
            if age <= self._stale:
                continue
            # robot_state is stale -> hardware likely deactivated by a reflex.
            if self._now() - self._last_recover < self._backoff:
                continue
            self._last_recover = self._now()
            self.get_logger().warn(
                f"robot_state stale {age:.2f}s -> attempting hardware+controller recovery")
            self._recover()

    def _recover(self):
        # Step 1: hardware -> ACTIVE (triggers franka_hardware on_activate ->
        # automaticErrorRecovery + interface reassign).
        if not self._set_hw.wait_for_service(timeout_sec=3.0):
            self.get_logger().error("set_hardware_component_state unavailable")
            return
        req = SetHardwareComponentState.Request()
        req.name = self._hw
        req.target_state = LifecycleState(id=LifecycleState.PRIMARY_STATE_ACTIVE,
                                          label="active")
        try:
            resp = self._set_hw.call(req)
        except Exception as e:
            self.get_logger().error(f"set_hardware_component_state failed: {e}")
            return
        if not resp.ok:
            self.get_logger().error("hardware did not reach ACTIVE; will retry after backoff")
            return
        self.get_logger().info("hardware -> ACTIVE (automaticErrorRecovery done)")

        # Step 2: wait for robot_state to actually resume before claiming interfaces.
        t0 = self._now()
        while self._now() - t0 < 3.0:
            with self._lock:
                fresh = (self._now() - self._last_state) < 0.3
            if fresh:
                break
            time.sleep(0.05)

        # Step 3: re-activate the controller set (strictness BEST_EFFORT so already-
        # active ones don't fail the whole call).
        if not self._switch.wait_for_service(timeout_sec=3.0):
            self.get_logger().error("switch_controller unavailable")
            return
        sreq = SwitchController.Request()
        sreq.activate_controllers = self._controllers
        sreq.strictness = SwitchController.Request.BEST_EFFORT
        sreq.activate_asap = False
        try:
            sresp = self._switch.call(sreq)
        except Exception as e:
            self.get_logger().error(f"switch_controller failed: {e}")
            return
        if sresp.ok:
            self.get_logger().info(f"controllers re-activated: {self._controllers}")
        else:
            self.get_logger().error(f"controller re-activation failed: {sresp.message}")

    def destroy_node(self):
        self._stop = True
        super().destroy_node()


def main():
    rclpy.init()
    node = RecoveryOrchestrator()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
