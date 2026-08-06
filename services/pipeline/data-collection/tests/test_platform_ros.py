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

import time
from collections.abc import Callable
from typing import Any
from unittest.mock import MagicMock

import pytest

from services.platform_registry import BASE_ODOM_TOPIC, ArmUnit
from services.platform_ros import RosArmClient, RosBaseClient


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
