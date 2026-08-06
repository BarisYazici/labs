import ast
import time
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from franka_vr.lift_jog import (  # noqa: E402
    ACTIVE,
    CANCEL_COMMAND,
    CANCEL_DEFERRED,
    CANCEL_NOTHING,
    CANCEL_NOW,
    CANCELLING,
    IDLE,
    PENDING,
    LiftGoalTracker,
    LiftJogController,
    LiftJogDriver,
    NO_COMMAND,
)


def _ctl(**kw):
    return LiftJogController(**kw)


def test_neutral_stick_issues_nothing():
    assert _ctl().update(0.0, 0.25, False, True, 1.0) == NO_COMMAND


def test_inside_the_deadzone_issues_nothing():
    assert _ctl(deadzone=0.3).update(0.29, 0.25, False, True, 1.0) == NO_COMMAND


def test_stick_up_issues_a_lookahead_goal_above_the_current_position():
    cmd = _ctl(lookahead_m=0.04).update(1.0, 0.25, False, True, 1.0)
    assert cmd.kind == "goal"
    assert abs(cmd.position - 0.29) < 1e-9


def test_stick_down_issues_a_lookahead_goal_below_the_current_position():
    cmd = _ctl(lookahead_m=0.04).update(-1.0, 0.25, False, True, 1.0)
    assert cmd.kind == "goal"
    assert abs(cmd.position - 0.21) < 1e-9


def test_goal_velocity_scales_with_deflection():
    ctl = _ctl(deadzone=0.3, min_velocity=0.005, max_velocity=0.045)
    full = ctl.update(1.0, 0.25, False, True, 1.0)
    assert abs(full.velocity - 0.045) < 1e-9
    ctl.reset()
    # deflection 0.65 -> shaped 0.5 -> midpoint of [0.005, 0.045]
    half = ctl.update(0.65, 0.25, False, True, 10.0)
    assert abs(half.velocity - 0.025) < 1e-9


def test_no_new_goal_while_one_is_in_progress():
    """franka_spine_server REJECTS a goal while a motion is running."""
    ctl = _ctl()
    assert ctl.update(1.0, 0.25, False, True, 1.0).kind == "goal"
    assert ctl.update(1.0, 0.26, True, True, 1.5) == NO_COMMAND
    assert ctl.update(1.0, 0.27, True, True, 2.0) == NO_COMMAND


def test_release_cancels_an_in_flight_goal():
    ctl = _ctl()
    ctl.update(1.0, 0.25, False, True, 1.0)
    assert ctl.update(0.0, 0.26, True, True, 1.2) == CANCEL_COMMAND


def test_release_with_no_goal_in_flight_is_a_no_op():
    assert _ctl().update(0.0, 0.25, False, True, 1.0) == NO_COMMAND


def test_reversal_cancels_then_issues_the_opposite_goal():
    ctl = _ctl(lookahead_m=0.04, command_period_s=0.0)
    assert ctl.update(1.0, 0.25, False, True, 1.0).kind == "goal"
    assert ctl.update(-1.0, 0.26, True, True, 1.2) == CANCEL_COMMAND
    nxt = ctl.update(-1.0, 0.26, False, True, 1.4)      # cancel landed
    assert nxt.kind == "goal" and abs(nxt.position - 0.22) < 1e-9


def test_disabling_cancels_an_in_flight_goal():
    ctl = _ctl()
    ctl.update(1.0, 0.25, False, True, 1.0)
    assert ctl.update(1.0, 0.26, True, False, 1.2) == CANCEL_COMMAND


def test_disabled_with_no_goal_issues_nothing():
    assert _ctl().update(1.0, 0.25, False, False, 1.0) == NO_COMMAND


def test_targets_are_clamped_to_the_soft_limits():
    ctl = _ctl(lookahead_m=0.04, min_position_m=0.0, max_position_m=0.50)
    assert abs(ctl.update(1.0, 0.48, False, True, 1.0).position - 0.50) < 1e-9
    ctl.reset()
    assert abs(ctl.update(-1.0, 0.02, False, True, 10.0).position - 0.0) < 1e-9


def test_at_the_limit_no_goal_is_issued():
    ctl = _ctl(max_position_m=0.50, min_position_m=0.0)
    assert ctl.update(1.0, 0.50, False, True, 1.0) == NO_COMMAND
    ctl.reset()
    assert ctl.update(-1.0, 0.0, False, True, 10.0) == NO_COMMAND


def test_goal_rate_is_limited():
    ctl = _ctl(command_period_s=0.2)
    assert ctl.update(1.0, 0.25, False, True, 1.0).kind == "goal"
    assert ctl.update(1.0, 0.29, False, True, 1.1) == NO_COMMAND     # 0.1 s later
    assert ctl.update(1.0, 0.29, False, True, 1.25).kind == "goal"   # 0.25 s later


def test_missing_or_non_finite_position_issues_nothing():
    ctl = _ctl()
    for bad in (None, float("nan"), float("inf")):
        assert ctl.update(1.0, bad, False, True, 1.0) == NO_COMMAND


def test_non_finite_axis_reads_as_neutral():
    ctl = _ctl()
    assert ctl.update(float("nan"), 0.25, False, True, 1.0) == NO_COMMAND
    ctl.update(1.0, 0.25, False, True, 2.0)
    assert ctl.update(float("nan"), 0.26, True, True, 2.2) == CANCEL_COMMAND


def test_invalid_construction_is_rejected():
    with pytest.raises(ValueError):
        LiftJogController(min_velocity=0.05, max_velocity=0.01)
    with pytest.raises(ValueError):
        LiftJogController(min_position_m=0.5, max_position_m=0.1)


_NODE = Path(__file__).parents[1] / "src" / "franka_vr" / "vr_teleop_node.py"


def test_node_defaults_the_lift_to_disabled():
    assert 'self.declare_parameter("lift.enabled", False)' in _NODE.read_text()


def test_node_uses_the_move_absolute_action_asynchronously():
    src = _NODE.read_text()
    assert "MoveAbsolute" in src
    assert "send_goal_async" in src
    # Blocking calls in the 15 Hz tick are forbidden (ARCHITECTURE.md section 4.4).
    assert "spin_until_future_complete" not in src


def test_lift_is_gated_by_the_same_operating_state_and_staleness_as_the_base():
    src = _NODE.read_text()
    assert "_tick_lift" in src
    lift_body = src[src.index("def _tick_lift"):]
    assert "self._base_gate_ok(now)" in lift_body
    assert "worst_stick_age_s(vr_infos, now)" in lift_body


def test_spine_message_types_are_never_referenced_bare():
    """franka_spine_msgs only exists in the jazzy-pin image, so every use must go
    through the attribute stashed inside the lift.enabled guard."""
    src = _NODE.read_text()
    assert "self._GetPosition.Request()" in src
    assert "self._MoveAbsolute.Goal()" in src
    assert "GetPosition.Request()" not in src.replace("self._GetPosition.Request()", "")
    assert "MoveAbsolute.Goal()" not in src.replace("self._MoveAbsolute.Goal()", "")


def test_cancel_before_the_goal_handle_arrives_is_remembered():
    src = _NODE.read_text()
    response = src[src.index("def _on_lift_goal_response"):]
    response = response[: response.index("def _on_lift_feedback")]
    assert "on_goal_accepted" in response
    assert "cancel_goal_async()" in response


def test_spine_fault_logging_is_throttled():
    result_body = _node_function_source("_on_lift_result")
    assert "throttle_duration_sec" in result_body


# ---------------------------------------------------------------------------
# LiftGoalTracker: the goal lifecycle, and the CANCELLING state that was missing.
# ---------------------------------------------------------------------------


def test_a_cancelled_goal_stays_busy_until_the_result_lands():
    """Regression for the paired arm watchdog faults of 2026-08-06.

    The node used to drop the goal handle the moment it asked for a cancel, so the
    jog re-armed while the spine was still decelerating and fired a fresh goal every
    tick into a server that was still busy ("spine goal rejected" in the franka-vr
    log). Upstream only accepts the next goal once the RESULT lands.
    """
    t = LiftGoalTracker()
    assert t.begin_send(0.0)
    assert t.on_accepted(0.1) is False
    assert t.state == ACTIVE
    assert t.begin_cancel(0.2) == CANCEL_NOW
    assert t.state == CANCELLING
    assert t.busy(0.3) is True          # cancel asked for, spine still moving
    t.on_finished()                     # result arrives
    assert t.busy(0.4) is False


def test_repeat_cancels_are_idempotent():
    """A held-then-released stick keeps asking; only the first ask may reach rclpy."""
    t = LiftGoalTracker()
    t.begin_send(0.0)
    t.on_accepted(0.1)
    assert t.begin_cancel(0.2) == CANCEL_NOW
    assert t.begin_cancel(0.3) == CANCEL_NOTHING
    assert t.begin_cancel(0.4) == CANCEL_NOTHING


def test_cancel_of_an_unacknowledged_goal_is_deferred_to_acceptance():
    t = LiftGoalTracker()
    t.begin_send(0.0)
    assert t.state == PENDING
    assert t.begin_cancel(0.05) == CANCEL_DEFERRED
    assert t.busy(0.06) is True
    assert t.on_accepted(0.1) is True   # caller must cancel it right now
    assert t.state == CANCELLING


def test_no_second_goal_while_one_is_pending_or_cancelling():
    t = LiftGoalTracker()
    assert t.begin_send(0.0) is True
    assert t.begin_send(0.1) is False   # PENDING
    t.on_accepted(0.2)
    assert t.begin_send(0.3) is False   # ACTIVE
    t.begin_cancel(0.4)
    assert t.begin_send(0.5) is False   # CANCELLING


def test_cancel_when_idle_does_nothing():
    assert LiftGoalTracker().begin_cancel(1.0) == CANCEL_NOTHING


def test_watchdog_fails_open_when_the_server_never_answers():
    """A lost response must not disable the jog for the rest of the session."""
    t = LiftGoalTracker(goal_timeout_s=2.0)
    t.begin_send(0.0)
    assert t.busy(1.9) is True
    assert t.busy(2.5) is False
    assert t.state == IDLE
    assert t.begin_send(2.6) is True


def test_a_goal_accepted_after_the_watchdog_gave_up_is_cancelled():
    """An orphan we stopped tracking must not be left driving the spine."""
    t = LiftGoalTracker(goal_timeout_s=2.0)
    t.begin_send(0.0)
    assert t.busy(3.0) is False          # watchdog released it
    assert t.on_accepted(3.1) is True    # late acceptance -> cancel it
    assert t.state == IDLE               # and stay out of the way of the next goal


def test_invalid_tracker_timeout_is_rejected():
    for bad in (0.0, -1.0, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            LiftGoalTracker(goal_timeout_s=bad)


# ---------------------------------------------------------------------------
# LiftJogDriver against a fake spine server. This is the whole tick-thread path.
# ---------------------------------------------------------------------------


class FakeSpineServer:
    """Accepts requests and completes NOTHING unless the test says so.

    Mirrors the shape rclpy actually gives the node: send_goal_async /
    cancel_goal_async publish a request and return immediately, and the answer (if
    any) arrives later on another thread as a callback. A server that never answers
    is the worst case the 15 Hz tick has to survive.
    """

    def __init__(self, can_send=True, can_cancel=True):
        self.sends = []
        self.cancels = 0
        self.can_send = can_send
        self.can_cancel = can_cancel

    def send_goal(self, position, velocity):
        if not self.can_send:
            return False
        self.sends.append((position, velocity))
        return True

    def cancel_goal(self):
        if not self.can_cancel:
            return False
        self.cancels += 1
        return True

    @property
    def calls(self):
        return len(self.sends) + self.cancels


def _driver(server, position=0.25, **kw):
    drv = LiftJogDriver(_ctl(**kw), server.send_goal, server.cancel_goal)
    drv.set_position(position)
    return drv


def test_tick_never_blocks_against_a_server_that_never_answers():
    """The load-bearing property: no future is waited on anywhere in the tick.

    franka_vr publishes BOTH arms' follower targets from this same thread, and each
    arm faults at 0.5 s of target staleness -- so one blocking call here drops the
    whole platform into FAULT_HOLD. Held stick, server never acknowledges: 5000
    ticks must still be effectively instantaneous.
    """
    server = FakeSpineServer()
    drv = _driver(server, command_period_s=0.0)
    started = time.monotonic()
    for i in range(5000):
        drv.tick(1.0, True, i * (1.0 / 15.0))
    elapsed = time.monotonic() - started
    # A single 0.5 s blocking call would already blow this by 10x.
    assert elapsed < 0.5, elapsed


def test_a_never_answered_goal_is_sent_once_not_once_per_tick():
    """No request storm while the server is silent -- one goal, then wait."""
    server = FakeSpineServer()
    drv = _driver(server, command_period_s=0.0)
    for i in range(100):
        drv.tick(1.0, True, i * (1.0 / 15.0))     # ~6.7 s, under the 15 s watchdog
    assert len(server.sends) == 1
    assert server.cancels == 0


def test_each_tick_makes_at_most_one_request():
    """Bounded per-tick work: never a loop, never a send and a cancel together."""
    server = FakeSpineServer()
    drv = _driver(server, command_period_s=0.0)
    axes = [1.0, 1.0, 0.0, -1.0, -1.0, 0.0, 1.0]
    before = 0
    for i, axis in enumerate(axes * 20):
        drv.tick(axis, True, i * (1.0 / 15.0))
        assert server.calls - before <= 1
        before = server.calls


def test_goals_chain_in_order_each_after_the_previous_result():
    """Preserved jog semantics: one short absolute goal at a time, chained upward."""
    server = FakeSpineServer()
    drv = _driver(server, position=0.25, lookahead_m=0.04, command_period_s=0.0)
    t = 0.0
    for step in range(3):
        drv.tick(1.0, True, t)
        t += 0.1
        drv.tick(1.0, True, t)            # still PENDING -> must not send again
        assert len(server.sends) == step + 1
        drv.on_goal_accepted(t)
        t += 0.1
        drv.tick(1.0, True, t)            # ACTIVE -> must not send again
        assert len(server.sends) == step + 1
        drv.set_position(server.sends[-1][0])   # the spine got there
        drv.on_goal_finished()
        t += 0.1
    assert [round(p, 9) for p, _v in server.sends] == [0.29, 0.33, 0.37]


def test_stick_release_halts_with_exactly_one_cancel():
    server = FakeSpineServer()
    drv = _driver(server, command_period_s=0.0)
    drv.tick(1.0, True, 0.0)
    drv.on_goal_accepted(0.1)
    for i in range(30):                   # stick released and held there
        drv.tick(0.0, True, 0.2 + i * (1.0 / 15.0))
    assert server.cancels == 1
    assert len(server.sends) == 1         # and no new goal while it stops


def test_gate_closing_halts_with_exactly_one_cancel():
    """Coordinator left FOLLOWING / a hand's Quest link went stale."""
    server = FakeSpineServer()
    drv = _driver(server, command_period_s=0.0)
    drv.tick(1.0, True, 0.0)
    drv.on_goal_accepted(0.1)
    for i in range(30):
        drv.tick(1.0, False, 0.2 + i * (1.0 / 15.0))
    assert server.cancels == 1
    assert len(server.sends) == 1


def test_reversal_waits_for_the_cancelled_goal_before_the_opposite_one():
    """Regression: the reversal used to spray rejected goals for the whole stop."""
    server = FakeSpineServer()
    drv = _driver(server, position=0.25, lookahead_m=0.04, command_period_s=0.0)
    drv.tick(1.0, True, 0.0)
    drv.on_goal_accepted(0.1)
    for i in range(20):                   # reversed, spine still decelerating
        drv.tick(-1.0, True, 0.2 + i * (1.0 / 15.0))
    assert server.cancels == 1
    assert len(server.sends) == 1
    drv.on_goal_finished()                # result lands -> spine free
    drv.tick(-1.0, True, 5.0)
    assert len(server.sends) == 2
    assert server.sends[1][0] < server.sends[0][0]


def test_release_before_acceptance_still_cancels():
    server = FakeSpineServer()
    drv = _driver(server, command_period_s=0.0)
    drv.tick(1.0, True, 0.0)
    drv.tick(0.0, True, 0.1)              # released while un-acknowledged
    assert server.cancels == 0            # nothing to cancel yet
    assert drv.on_goal_accepted(0.2) is True
    assert drv.tracker.state == CANCELLING


def test_a_send_that_could_not_be_made_is_retried_on_the_next_tick():
    """No action server yet: do not burn a whole command period on a no-op."""
    server = FakeSpineServer(can_send=False)
    drv = _driver(server, command_period_s=10.0)
    drv.tick(1.0, True, 0.0)
    assert drv.is_idle()
    server.can_send = True
    drv.tick(1.0, True, 0.1)              # far inside command_period_s
    assert len(server.sends) == 1


def test_a_cancel_that_could_not_be_made_releases_the_tracker():
    server = FakeSpineServer(can_cancel=False)
    drv = _driver(server, command_period_s=0.0)
    drv.tick(1.0, True, 0.0)
    drv.on_goal_accepted(0.1)
    drv.tick(0.0, True, 0.2)
    assert drv.is_idle()


def test_driver_ignores_unusable_positions():
    drv = _driver(FakeSpineServer(), position=0.25)
    for bad in (None, "x", float("nan"), float("inf")):
        drv.set_position(bad)
        assert drv.position == 0.25


# ---------------------------------------------------------------------------
# The node's lift path must contain no blocking call. Source-level, like
# test_blas_thread_cap.py, so it runs in the host suite without rclpy.
# ---------------------------------------------------------------------------

#  Every rclpy API on this path that waits for something, or that reaches into rmw
#  for a graph query whose latency is a function of discovery rather than of us.
#  Matched as CALLED NAMES via ast, not as substrings, so prose about them is fine.
_BLOCKING_CALLS = frozenset({
    "spin_until_future_complete",
    "spin_once",
    "wait_for_server",
    "wait_for_service",
    "server_is_ready",
    "service_is_ready",
    "sleep",
    "result",
    "cancel_goal",
    "get_result",
    "join",
})

_LIFT_TICK_PATH = ("_tick_lift", "_send_lift_goal", "_cancel_lift_goal")


def _node_function(name):
    tree = ast.parse(_NODE.read_text())
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == name:
            return node
    raise AssertionError(f"{name} not found in vr_teleop_node.py")


def _node_function_source(name):
    return ast.get_source_segment(_NODE.read_text(), _node_function(name))


def _called_names(name):
    """Every function/method name called anywhere inside the given node method."""
    called = set()
    for node in ast.walk(_node_function(name)):
        if isinstance(node, ast.Call):
            if isinstance(node.func, ast.Attribute):
                called.add(node.func.attr)
            elif isinstance(node.func, ast.Name):
                called.add(node.func.id)
    return called


def _call_linenos(name, called_name):
    return sorted(
        node.lineno
        for node in ast.walk(_node_function(name))
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == called_name
    )


@pytest.mark.parametrize("func", _LIFT_TICK_PATH)
def test_the_lift_tick_path_contains_no_blocking_call(func):
    offenders = _called_names(func) & _BLOCKING_CALLS
    assert not offenders, f"{func} must not call {sorted(offenders)}"


@pytest.mark.parametrize("func", _LIFT_TICK_PATH)
def test_the_lift_tick_path_reads_no_ros_parameters(func):
    """get_parameter takes the node parameter lock and builds a Parameter object;
    every lift parameter is read once in __init__ instead."""
    assert "get_parameter" not in _called_names(func)


def test_the_lift_tick_path_only_uses_the_async_action_api():
    sends = _called_names("_send_lift_goal")
    assert "send_goal_async" in sends
    assert "cancel_goal_async" in _called_names("_cancel_lift_goal")


def test_the_server_readiness_graph_query_runs_off_the_tick_thread():
    assert "server_is_ready" in _called_names("_poll_lift_position")
    assert "self._lift_server_ready" in _node_function_source("_poll_lift_position")


def test_the_result_is_always_reaped_even_for_a_cancelled_goal():
    """rclpy frees a goal's feedback callback ONLY from the get_result future
    (_remove_pending_result_request in rclpy/action/client.py is the single delete
    site for ActionClient._feedback_callbacks), so skipping it on the cancel path
    leaks one entry per cancelled goal for the life of the process."""
    reap = _call_linenos("_on_lift_goal_response", "get_result_async")
    cancel = _call_linenos("_on_lift_goal_response", "cancel_goal_async")
    assert reap and cancel
    assert reap[0] < cancel[0], "get_result_async must be registered before the cancel"


def test_the_cancel_keeps_the_goal_handle():
    """Dropping it re-armed the jog mid-deceleration -- see LiftGoalTracker."""
    fn = _node_function("_cancel_lift_goal")
    assert "cancel_goal_async" in _called_names("_cancel_lift_goal")
    for node in ast.walk(fn):
        if isinstance(node, ast.Assign):
            for target in node.targets:
                assert not (
                    isinstance(target, ast.Attribute)
                    and target.attr == "_lift_goal_handle"
                ), "the cancel must not drop the handle; the goal runs until its result"
