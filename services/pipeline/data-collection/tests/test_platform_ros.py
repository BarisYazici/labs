"""Client-level unit tests for the real ROS wiring in services/platform_ros.py.

These use a bare MagicMock ROS node (rclpy itself is stubbed by conftest.py's
_ROS_MODULES on a machine with no ROS 2 install), so ``create_subscription`` /
``create_client`` never touch a real DDS layer — only the client classes' own
Python-side bookkeeping (locks, caches, callbacks) is under test.

M10 (Task 4 fix-round-1): regression coverage for
- (a) TRANSIENT_LOCAL latched-before-wait: a state delivered before wait_for_state
  is entered must not block.
- (b) wait_for_state raises once its deadline passes with no state ever delivered.
- (c) construction order: invoking a subscription callback the instant
  create_subscription() returns (simulating a latched sample racing the rest of
  __init__) must not raise — this is the C2 fix.
- (d) RosBaseClient odom age accounting, fresh vs. stale.
"""

from __future__ import annotations

import sys
import time
from collections.abc import Callable
from typing import Any
from unittest.mock import MagicMock

import pytest

from services import platform_ros
from services.platform_registry import BASE_ODOM_TOPIC, ArmUnit, PlatformRegistry
from services.platform_ros import RosArmClient, RosBaseClient, _call, build_platform_service


def make_unit(name: str = "left") -> ArmUnit:
    return ArmUnit.from_namespace(name)


def make_node() -> MagicMock:
    """A MagicMock ROS node whose create_client/create_subscription calls are
    independently trackable (each call returns its own MagicMock, and
    call_args_list lets a test recover the callback it was given)."""
    node = MagicMock()
    node.create_client.side_effect = lambda *a, **k: MagicMock()
    node.create_subscription.side_effect = lambda *a, **k: MagicMock()
    return node


def _find_subscription_callback(node: MagicMock, topic: str) -> Callable[[Any], None]:
    """Return the callback passed to create_subscription(..., topic, callback, ...)."""
    for call in node.create_subscription.call_args_list:
        if call.args[1] == topic:
            return call.args[2]
    raise AssertionError(f"no create_subscription call for topic {topic!r}")


def test_wait_for_state_returns_immediately_when_state_is_already_latched() -> None:
    """(a) A state delivered before wait_for_state is entered must not block —
    the TRANSIENT_LOCAL state topic can latch its value before a caller starts
    waiting, and a bare cond.wait() would otherwise stall for the full timeout."""
    client = RosArmClient(make_node(), make_unit())
    client._on_state(MagicMock(data="FOLLOWING"))

    started = time.monotonic()
    client.wait_for_state({"FOLLOWING"}, 20.0)
    elapsed = time.monotonic() - started

    assert elapsed < 0.05


def test_wait_for_state_raises_after_timeout_when_no_state_ever_arrives() -> None:
    """(b) No latched/late state -> raises once the (short) deadline passes, and
    doesn't wait past it."""
    client = RosArmClient(make_node(), make_unit())

    started = time.monotonic()
    with pytest.raises(RuntimeError, match="UNKNOWN"):
        client.wait_for_state({"FOLLOWING"}, 0.05)
    elapsed = time.monotonic() - started

    assert elapsed >= 0.05
    assert elapsed < 1.0


def test_construction_order_regression_latched_callback_does_not_raise() -> None:
    """(c) C2 regression: a subscription callback invoked the instant
    create_subscription() returns (i.e. before the rest of __init__ has run, in
    the pre-fix ordering) must not raise AttributeError. Exercises both the
    state and mux-status callbacks, which is exactly the pair that was
    previously wired up before self._state_changed existed."""
    node = make_node()
    unit = make_unit()
    client = RosArmClient(node, unit)

    state_callback = _find_subscription_callback(node, unit.state_topic)
    status_callback = _find_subscription_callback(node, unit.mux_status_topic)

    state_callback(MagicMock(data="READY"))
    status_callback(MagicMock(data="active_source=idle state=idle"))

    assert client.coordinator_state() == "READY"
    assert client.mux_status() == "active_source=idle state=idle"


def test_base_client_odom_age_accounting_fresh_vs_stale() -> None:
    """(d) None before any message; fresh (near-zero) immediately after one;
    growing as time passes."""
    node = make_node()
    client = RosBaseClient(node)
    assert client.last_odom_age_s() is None

    odom_callback = _find_subscription_callback(node, BASE_ODOM_TOPIC)
    odom_callback(MagicMock())

    fresh_age = client.last_odom_age_s()
    assert fresh_age is not None
    assert fresh_age < 0.05

    time.sleep(0.05)
    stale_age = client.last_odom_age_s()
    assert stale_age is not None
    assert stale_age > fresh_age


def test_build_platform_service_degrades_gracefully_when_franka_spine_msgs_missing(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Escaped-defect regression: the vanilla-ROS-jazzy data-collection image (no
    colcon-built franka_spine_msgs layer) crash-looped on startup because
    RosSpineClient's lazy import raised ModuleNotFoundError straight out of
    build_platform_service, and only RuntimeError is tolerated at the lifespan
    call site (see main.py's _init_platform_service_or_warn). Hiding the module
    via sys.modules (set to None, which forces the import machinery to raise
    ModuleNotFoundError regardless of whether this test runs on a real-ROS or a
    conftest-stubbed machine) reproduces exactly that missing-package condition.

    build_platform_service must swallow it, build the service with no spine
    client, and let PlatformService.status() surface a per-unit spine error
    instead of leaving the whole app dead.
    """
    monkeypatch.setitem(sys.modules, "franka_spine_msgs", None)
    monkeypatch.setitem(sys.modules, "franka_spine_msgs.srv", None)

    registry = PlatformRegistry(
        arms=(make_unit(),), has_spine=True, has_base=False, inference_enabled=True
    )
    robot_service = MagicMock()
    robot_service.node = make_node()

    service = build_platform_service(registry, robot_service)
    status = service.status()

    assert status.spine is not None
    assert status.spine.ros_reachable is False
    assert status.spine.error is not None
    assert "franka_spine_msgs not installed" in status.spine.error


def _timing_out_client() -> MagicMock:
    """A service client whose call_async future never completes."""
    client = MagicMock()
    client.srv_name = "/left/controller_coordinator/stop"
    client.wait_for_service.return_value = True
    future = MagicMock()
    future.done.return_value = False
    client.call_async.return_value = future
    return client


def test_call_evicts_the_pending_request_when_the_service_times_out() -> None:
    """rclpy files every call_async future in the client's pending-request map and only
    evicts it when the response is taken. A spine/mux that stops answering is polled on
    every GET /api/v1/platform, so without this eviction each tick leaks one future for
    the lifetime of the process."""
    client = _timing_out_client()

    with pytest.raises(RuntimeError, match="Service timed out"):
        _call(client, MagicMock(), service_timeout_s=0.01, response_timeout_s=0.01)

    client.remove_pending_request.assert_called_once_with(client.call_async.return_value)


def test_call_does_not_evict_a_request_that_completed() -> None:
    """A completed call is already evicted by rclpy when its response is taken; calling
    remove_pending_request again would be at best pointless bookkeeping."""
    client = _timing_out_client()
    client.call_async.return_value.done.return_value = True

    _call(client, MagicMock(), service_timeout_s=0.01, response_timeout_s=0.01)

    client.remove_pending_request.assert_not_called()


def test_arm_trigger_evicts_the_pending_request_when_the_coordinator_times_out(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Same leak on the arm-action path: a coordinator that stops answering is triggered
    by every Engage/Stop press."""
    monkeypatch.setattr(platform_ros, "ARM_RESPONSE_TIMEOUT_S", 0.01)
    client = RosArmClient(make_node(), make_unit())
    stop = _timing_out_client()
    client._triggers["stop"] = stop

    with pytest.raises(RuntimeError, match="stop: timed out"):
        client.trigger("stop")

    stop.remove_pending_request.assert_called_once_with(stop.call_async.return_value)


# -- hardware-component recovery (fault-reset path) ---------------------------


def make_mobile_unit(name: str = "left") -> ArmUnit:
    """fr3_mobile_duo's layout: one root CM, per-arm prefixed hardware component."""
    return ArmUnit.from_namespace(
        name,
        controller_manager_namespace="/controller_manager",
        robot_state_broadcaster="{arm}_franka_robot_state_broadcaster",
        hardware_component="{arm}_FrankaHardwareInterface",
    )


def _component(name: str, label: str) -> MagicMock:
    entry = MagicMock()
    entry.name = name
    entry.state.label = label
    return entry


def _responding_client(response: Any) -> MagicMock:
    """A service client whose call_async resolves immediately with ``response``."""
    client = MagicMock()
    client.wait_for_service.return_value = True
    future = MagicMock()
    future.done.return_value = True
    future.result.return_value = response
    future.add_done_callback.side_effect = lambda cb: cb(future)
    client.call_async.return_value = future
    return client


def test_hardware_clients_are_only_created_for_a_rig_that_declares_a_component() -> None:
    """fr3_droid declares none: no controller_manager client is created at all, so the
    fault-reset flow cannot accidentally address a guessed component name."""
    droid = RosArmClient(make_node(), make_unit())
    assert droid._list_hardware is None
    assert droid._set_hardware_state is None
    with pytest.raises(RuntimeError, match="declares no ros2_control hardware component"):
        droid.hardware_component_state()
    with pytest.raises(RuntimeError, match="declares no ros2_control hardware component"):
        droid.activate_hardware_component()


def test_hardware_clients_are_created_on_the_arm_s_controller_manager() -> None:
    node = make_node()
    RosArmClient(node, make_mobile_unit())
    created = [call.args[1] for call in node.create_client.call_args_list]
    assert "/controller_manager/list_hardware_components" in created
    assert "/controller_manager/set_hardware_component_state" in created


def test_hardware_component_state_picks_this_arm_s_component_out_of_the_list() -> None:
    client = RosArmClient(make_node(), make_mobile_unit())
    response = MagicMock()
    response.component = [
        _component("TmrHardware", "active"),
        _component("right_FrankaHardwareInterface", "active"),
        _component("left_FrankaHardwareInterface", "inactive"),
    ]
    client._list_hardware = _responding_client(response)

    assert client.hardware_component_state() == "inactive"


def test_hardware_component_state_fails_loudly_on_an_unknown_component_name() -> None:
    """A misconfigured name must not read as 'inactive' and trigger a pointless
    activation of nothing — it names the components the CM actually loaded."""
    client = RosArmClient(make_node(), make_mobile_unit())
    response = MagicMock()
    response.component = [_component("TmrHardware", "active")]
    client._list_hardware = _responding_client(response)

    with pytest.raises(RuntimeError, match="knows no hardware component"):
        client.hardware_component_state()


def test_activate_hardware_component_requests_the_active_lifecycle_state() -> None:
    client = RosArmClient(make_node(), make_mobile_unit())
    response = MagicMock()
    response.ok = True
    set_client = _responding_client(response)
    client._set_hardware_state = set_client

    client.activate_hardware_component()

    request = set_client.call_async.call_args.args[0]
    assert request.name == "left_FrankaHardwareInterface"


def test_activate_hardware_component_raises_when_the_controller_manager_refuses() -> None:
    """No silent retry: a refused transition surfaces as the failing fault-reset step."""
    client = RosArmClient(make_node(), make_mobile_unit())
    response = MagicMock()
    response.ok = False
    response.state.label = "unconfigured"
    client._set_hardware_state = _responding_client(response)

    with pytest.raises(RuntimeError, match="refused"):
        client.activate_hardware_component()
