#!/usr/bin/env python3
"""Substitute Quest left-stick driver for the fr3_mobile_duo spine lift jog.

`franka-vr-mobile` cannot start at all on a host with no physical Quest
attached: `_make_oculus_reader()` raises before `vr_teleop_node.py` ever
reaches the code that reads the left stick, gates on the coordinators, or
talks to the spine (see `deployments/fr3_mobile_duo/README.md`, "Known
limitations"). This script exercises the REAL, ROS-free
`franka_vr.lift_jog.LiftJogController` (unit-tested separately) against the
REAL, live `franka_spine_node` action/service endpoints, replicating
`vr_teleop_node.py`'s `_tick_lift` / `_send_lift_goal` /
`_on_lift_goal_response` / `_on_lift_feedback` / `_on_lift_result` /
`_cancel_lift_goal` state machine field-for-field (same lock discipline, same
`goal_active` definition, same gate composition via `franka_vr.base_twist
.gate_open` over the two `controller_coordinator/state` topics) -- just driven
by a scripted axis sequence instead of a physical stick.

This proves the state machine and the real move_absolute/get_position wiring,
not the physical Quest -> axis mapping (that stays PENDING-HUMAN, same
precedent as base/arm direction checks elsewhere in this plan).

Run inside a one-off container from the franka-vr image (it has
franka_spine_msgs + franka_vr installed already), on host networking and the
mobile-duo ROS_DOMAIN_ID, bypassing the oculus-reader-dependent entrypoint
entirely (never `docker compose up franka-vr`, just a throwaway `docker run`
with a shell command):

    cd deployments/fr3_mobile_duo
    docker run --rm -i --network host \\
      -e ROS_DOMAIN_ID=59 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \\
      -e CYCLONEDDS_URI=file:///workspace/cyclonedds.xml \\
      -v "$(pwd)/../common/cyclonedds.xml:/workspace/cyclonedds.xml:ro" \\
      -v "$(pwd)/scripts/sim_lift_driver.py:/workspace/sim_lift_driver.py:ro" \\
      registry.localhost/labs/franka-vr:mobile \\
      bash -lc 'source /opt/ros/jazzy/setup.bash && \\
                source /workspace/franka_ros2_src/install/setup.bash && \\
                source /workspace/install/setup.bash && \\
                python3 /workspace/sim_lift_driver.py --schedule "1.0:4.0"'

Axis convention matches `vr_teleop_node._tick_lift` (`leftJS[1]`): +1.0 ==
stick fully up == spine rises, -1.0 == stick fully down == spine descends,
matching the direction contract in the task-24 gate brief.

--schedule is a comma-separated list of `axis:duration_s` pairs applied in
sequence, e.g.:
    "1.0:4.0"              hold up 4s                          (jog cadence)
    "1.0:2.0,0.0:2.0"      hold up, release                    (cancel on release)
    "1.0:2.0,-1.0:2.0"     hold up, slam down                  (reversal)
    "1.0:20.0"             hold up until the soft limit/fault   (limits, fault surfacing)
The axis is reset to 0.0 (released) after the schedule completes, and the
script waits briefly so a trailing cancel lands before it exits.
"""
import argparse
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from franka_vr.base_twist import gate_open
from franka_vr.lift_jog import LiftJogController

GATE_TOPICS = [
    "/left/controller_coordinator/state",
    "/right/controller_coordinator/state",
]

GATE_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
)


class SimLiftDriver(Node):
    def __init__(self, args):
        super().__init__("sim_lift_driver")
        self._args = args
        self._cbg = ReentrantCallbackGroup()

        # franka_spine_msgs only exists in the jazzy-pin (franka-vr) image, same
        # reason vr_teleop_node.py imports it inside the lift.enabled guard.
        from franka_spine_msgs.action import MoveAbsolute
        from franka_spine_msgs.srv import GetPosition
        self._MoveAbsolute = MoveAbsolute
        self._GetPosition = GetPosition

        self._lift = LiftJogController(
            deadzone=args.deadzone,
            lookahead_m=args.lookahead_m,
            min_velocity=args.min_velocity,
            max_velocity=args.max_velocity,
            min_position_m=args.min_position_m,
            max_position_m=args.max_position_m,
            command_period_s=args.command_period_s,
        )
        self._accel = args.acceleration
        self._decel = args.deceleration

        self._gate_lock = threading.Lock()
        self._gate_states = {t: ("UNKNOWN", float("-inf")) for t in GATE_TOPICS}
        for topic in GATE_TOPICS:
            self.create_subscription(
                String, topic,
                lambda msg, t=topic: self._on_gate(t, msg),
                GATE_QOS, callback_group=self._cbg,
            )

        self._lift_lock = threading.Lock()
        self._lift_goal_handle = None
        self._lift_position = None
        # Same meaning as vr_teleop_node.py: True between "goal sent" and "goal
        # handle received", so a cancel landing in that window is remembered
        # instead of dropped.
        self._lift_goal_pending = False
        self._lift_cancel_requested = False

        self._action = ActionClient(
            self, self._MoveAbsolute, args.action_name, callback_group=self._cbg
        )
        self._position_client = self.create_client(
            self._GetPosition, args.position_service, callback_group=self._cbg
        )

        self._axis_lock = threading.Lock()
        self._axis = 0.0

        self.log_rows = []  # (t, axis, enabled, goal_active, position, command_kind)

        self.create_timer(1.0 / args.hz, self._tick, callback_group=self._cbg)
        self.create_timer(0.5, self._poll_position, callback_group=self._cbg)

    # -- stick injection -------------------------------------------------
    def set_axis(self, value: float) -> None:
        with self._axis_lock:
            self._axis = value

    # -- gate (mirrors vr_teleop_node._base_gate_ok) ----------------------
    def _on_gate(self, topic, msg):
        with self._gate_lock:
            self._gate_states[topic] = (msg.data, time.monotonic())

    def _gate_ok(self, now):
        with self._gate_lock:
            entries = list(self._gate_states.values())
        return gate_open(entries, now)

    # -- position polling (mirrors _poll_lift_position/_on_lift_position_response) --
    def _poll_position(self):
        with self._lift_lock:
            if self._lift_goal_handle is not None:
                return  # action feedback supplies it at 10 Hz during a goal
        if not self._position_client.service_is_ready():
            return
        future = self._position_client.call_async(self._GetPosition.Request())
        future.add_done_callback(self._on_position_response)

    def _on_position_response(self, future):
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001 - a dead service must not kill the driver
            self.get_logger().warning(f"spine get_position failed: {exc}", throttle_duration_sec=5.0)
            return
        if response is not None and getattr(response, "success", False):
            with self._lift_lock:
                self._lift_position = float(response.position)

    # -- the state machine (mirrors _tick_lift) ---------------------------
    def _tick(self):
        now = time.monotonic()
        with self._axis_lock:
            axis = self._axis
        enabled = self._gate_ok(now)
        with self._lift_lock:
            goal_active = self._lift_goal_handle is not None or self._lift_goal_pending
            position = self._lift_position
        command = self._lift.update(axis, position, goal_active, enabled, now)
        self.log_rows.append((now, axis, enabled, goal_active, position, command.kind))
        if command.kind == "goal":
            self._send_goal(command)
        elif command.kind == "cancel":
            self._cancel_goal()

    def _send_goal(self, command):
        if not self._action.server_is_ready():
            self.get_logger().warning("spine action server not ready", throttle_duration_sec=5.0)
            return
        goal = self._MoveAbsolute.Goal()
        goal.position = float(command.position)
        goal.velocity = float(command.velocity)
        goal.acceleration = float(self._accel)
        goal.deceleration = float(self._decel)
        with self._lift_lock:
            self._lift_goal_pending = True
            self._lift_cancel_requested = False
        future = self._action.send_goal_async(goal, feedback_callback=self._on_feedback)
        future.add_done_callback(self._on_goal_response)
        self.get_logger().info(f"goal sent: target={goal.position:.3f} v={goal.velocity:.3f}")

    def _on_goal_response(self, future):
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f"spine goal send failed: {exc}", throttle_duration_sec=5.0)
            with self._lift_lock:
                self._lift_goal_pending = False
                self._lift_cancel_requested = False
            return
        if handle is None or not handle.accepted:
            self.get_logger().info("spine goal rejected", throttle_duration_sec=5.0)
            with self._lift_lock:
                self._lift_goal_pending = False
                self._lift_cancel_requested = False
            return
        with self._lift_lock:
            self._lift_goal_pending = False
            cancel_now = self._lift_cancel_requested
            self._lift_cancel_requested = False
            self._lift_goal_handle = None if cancel_now else handle
        if cancel_now:
            handle.cancel_goal_async()
            return
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_feedback(self, feedback):
        with self._lift_lock:
            self._lift_position = float(feedback.feedback.current_position)

    def _on_result(self, future):
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f"spine goal result failed: {exc}", throttle_duration_sec=5.0)
            result = None
        with self._lift_lock:
            self._lift_goal_handle = None
        if result is not None and not getattr(result.result, "success", True):
            self.get_logger().error(
                f"spine motion failed: stop_by={result.result.stop_by} error={result.result.error}",
                throttle_duration_sec=5.0,
            )

    def _cancel_goal(self):
        with self._lift_lock:
            handle = self._lift_goal_handle
            self._lift_goal_handle = None
            if handle is None and self._lift_goal_pending:
                self._lift_cancel_requested = True
        if handle is not None:
            handle.cancel_goal_async()
        self.get_logger().info("cancel issued")


def run_schedule(node: SimLiftDriver, schedule):
    for axis, duration in schedule:
        node.set_axis(axis)
        node.get_logger().info(f"axis -> {axis:+.2f} for {duration:.2f}s")
        time.sleep(duration)


def parse_schedule(text: str):
    schedule = []
    for pair in text.split(","):
        axis_s, dur_s = pair.split(":")
        schedule.append((float(axis_s), float(dur_s)))
    return schedule


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--action-name", default="/franka_spine_node/move_absolute")
    p.add_argument("--position-service", default="/franka_spine_node/get_position")
    # Defaults mirror deployments/fr3_mobile_duo/config_vr.yml's lift.* block.
    p.add_argument("--deadzone", type=float, default=0.3)
    p.add_argument("--lookahead-m", type=float, default=0.05)
    p.add_argument("--min-velocity", type=float, default=0.005)
    p.add_argument("--max-velocity", type=float, default=0.05)
    p.add_argument("--acceleration", type=float, default=0.2)
    p.add_argument("--deceleration", type=float, default=0.2)
    p.add_argument("--min-position-m", type=float, default=0.05)
    p.add_argument("--max-position-m", type=float, default=0.40)
    p.add_argument("--command-period-s", type=float, default=0.2)
    p.add_argument("--hz", type=float, default=15.0)
    p.add_argument(
        "--schedule", default="1.0:4.0",
        help="comma-separated axis:duration_s pairs, e.g. '1.0:4.0,0.0:2.0,-1.0:4.0'",
    )
    p.add_argument(
        "--print-rows", type=int, default=60,
        help="how many trailing (t, axis, enabled, goal_active, position, cmd) rows to print at exit",
    )
    args = p.parse_args()
    schedule = parse_schedule(args.schedule)

    rclpy.init()
    node = SimLiftDriver(args)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        time.sleep(1.0)  # let the gate subscriptions/action client discover their peers
        run_schedule(node, schedule)
        node.set_axis(0.0)
        time.sleep(1.5)  # let a trailing cancel land before shutdown
    finally:
        print("--- trailing state-machine rows (t, axis, enabled, goal_active, position, cmd) ---")
        for row in node.log_rows[-args.print_rows:]:
            print(row)
        executor.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
