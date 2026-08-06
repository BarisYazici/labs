"""The mux client and the startup idle-reset must follow the registry, not a constant.

Before this task ``get_control_mux`` built a single ``RosMuxParameterClient`` against
the hardcoded ``/fr3/control_source_mux``, and ``main``'s lifespan drove that one node
to idle. On a left/right deployment that node does not exist, so startup either armed
nothing or aborted the whole backend. Both now fan out over the registry's arms.
"""

from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

import dependencies
from models.control_mode import ControlMode
from services.control_mode import (
    STARTUP_RESET_ATTEMPTS,
    ControlModeService,
    MultiMuxParameterClient,
    StartupResetState,
)

# Sibling test modules, imported by bare name (pytest puts tests/ on sys.path).
from test_control_mode_service import FakeMux
from test_platform_service import make_registry

MOBILE = make_registry()  # arms: left, right
DROID = make_registry(arms=("fr3",), spine=False, base=False, inference=True)


class FakeRosMux:
    """Stand-in for RosMuxParameterClient, recording the node it was built for."""

    def __init__(self, robot_service, mux_node: str, fail: bool = False, fail_times: int = 0) -> None:
        self.robot_service = robot_service
        self.mux_node = mux_node
        self.fail = fail
        self.fail_times = fail_times  # transient failures, e.g. mux not discovered yet
        self.sets: list[str] = []

    def get_active_source(self) -> str:
        return "idle"

    def set_active_source(self, source: str) -> None:
        self.sets.append(source)
        if self.fail_times > 0:
            self.fail_times -= 1
            raise RuntimeError(f"Control source mux service unavailable: {self.mux_node}")
        if self.fail:
            raise RuntimeError(f"Control source mux service unavailable: {self.mux_node}")


class NoSleep:
    """Records the retry delays instead of spending them."""

    def __init__(self) -> None:
        self.delays: list[float] = []

    def __call__(self, seconds: float) -> None:
        self.delays.append(seconds)


@pytest.fixture
def startup_state(monkeypatch):
    """Give each test its own process-wide startup-reset state."""
    state = StartupResetState()
    monkeypatch.setattr(dependencies, "_startup_reset_state", state)
    return state


@pytest.fixture
def mux_env(monkeypatch):
    """Install a fake ROS mux client factory and a clean process-wide mux singleton."""

    def _install(registry, failing_nodes: set[str] | None = None, fail_times: int = 0):
        failing = failing_nodes or set()
        # Insertion-ordered, so the keys are the nodes in construction order.
        clients: dict[str, FakeRosMux] = {}

        def factory(robot_service, mux_node):
            client = FakeRosMux(
                robot_service, mux_node, fail=mux_node in failing, fail_times=fail_times
            )
            clients[mux_node] = client
            return client

        monkeypatch.setattr(dependencies, "_control_mux_instance", None, raising=False)
        monkeypatch.setattr(dependencies, "get_platform_registry", lambda: registry)
        monkeypatch.setattr(dependencies, "RosMuxParameterClient", factory)
        return clients

    yield _install
    dependencies._control_mux_instance = None


def test_get_control_mux_builds_one_client_per_declared_arm(mux_env):
    clients = mux_env(MOBILE)

    mux = dependencies.get_control_mux(robot_service=MagicMock())

    assert list(clients) == ["/left/control_source_mux", "/right/control_source_mux"]
    mux.set_active_source("vr")
    assert clients["/left/control_source_mux"].sets == ["vr"]
    assert clients["/right/control_source_mux"].sets == ["vr"]


def test_get_control_mux_targets_the_fr3_droid_node_unchanged(mux_env):
    """fr3_droid must land on exactly the node the deleted MUX_NODE constant named."""
    clients = mux_env(DROID)

    dependencies.get_control_mux(robot_service=MagicMock())

    assert list(clients) == ["/fr3/control_source_mux"]


def test_startup_reset_drives_every_arm_to_idle(mux_env, startup_state):
    clients = mux_env(MOBILE)

    assert dependencies.reset_control_mux_to_idle(MagicMock()) is True

    assert clients["/left/control_source_mux"].sets == ["idle"]
    assert clients["/right/control_source_mux"].sets == ["idle"]
    assert startup_state.unconfirmed_reason is None


def test_startup_reset_degrades_instead_of_aborting_when_one_arm_is_unreachable(
    mux_env, startup_state
):
    """A lifespan exception is fatal to startup; one late mux must not take the app down."""
    clients = mux_env(MOBILE, failing_nodes={"/right/control_source_mux"})
    sleep = NoSleep()

    result = dependencies.reset_control_mux_to_idle(MagicMock(), sleep=sleep)  # must not raise

    assert result is False
    # Every attempt drove the healthy arm to idle and attempted the failing one.
    assert clients["/left/control_source_mux"].sets == ["idle"] * STARTUP_RESET_ATTEMPTS
    assert clients["/right/control_source_mux"].sets == ["idle"] * STARTUP_RESET_ATTEMPTS
    assert len(sleep.delays) == STARTUP_RESET_ATTEMPTS - 1  # no sleep after the last attempt
    assert startup_state.unconfirmed_reason is not None


def test_startup_reset_retries_a_late_mux_before_giving_up(mux_env, startup_state):
    """fr3_droid, single-entry registry: DDS discovery lag must not poison the flag."""
    clients = mux_env(DROID, fail_times=2)  # succeeds on the third attempt
    sleep = NoSleep()

    assert dependencies.reset_control_mux_to_idle(MagicMock(), sleep=sleep) is True

    assert clients["/fr3/control_source_mux"].sets == ["idle", "idle", "idle"]
    assert sleep.delays == [dependencies.STARTUP_RESET_RETRY_DELAY_S] * 2
    assert startup_state.unconfirmed_reason is None  # confirmed, nothing sticky


def test_startup_reset_degrades_when_the_ros_node_is_not_connected(monkeypatch, startup_state):
    """Building the clients raises on a degraded ROS start; startup still proceeds."""
    monkeypatch.setattr(dependencies, "_control_mux_instance", None, raising=False)
    monkeypatch.setattr(dependencies, "get_platform_registry", lambda: MOBILE)
    robot_service = MagicMock()
    robot_service.node = None

    assert dependencies.reset_control_mux_to_idle(robot_service, sleep=NoSleep()) is False

    # Nothing was cached, so a later request retries the construction.
    assert dependencies._control_mux_instance is None
    assert startup_state.unconfirmed_reason is not None


# --- sticky "startup reset unconfirmed" flag ----------------------------------------


def make_service(mux, state) -> ControlModeService:
    """Build a ControlModeService over ``mux`` with the background refresher stopped."""
    teleop = MagicMock()
    teleop.get_teleop_status.return_value = SimpleNamespace(is_active=False)
    recording = MagicMock()
    recording.current_state.name = "IDLE"
    service = ControlModeService(mux, teleop, MagicMock(), recording, startup_reset=state)
    service.shutdown()
    return service


def test_inherited_armed_source_is_never_reported_available(mux_env, startup_state):
    """The hazard: backend-only restart while the mux stays armed at vr.

    The reset fails every retry, then the refresher reads ``vr`` — an armed source
    this backend never commanded and whose teleop nodes it does not own. It must not
    be served as an available TELEOP mode.
    """
    mux_env(MOBILE, failing_nodes={"/left/control_source_mux", "/right/control_source_mux"})
    assert dependencies.reset_control_mux_to_idle(MagicMock(), sleep=NoSleep()) is False

    # The refresher now reads the inherited armed source, freshly, with no error.
    service = make_service(MultiMuxParameterClient({"left": FakeMux("vr")}), startup_state)

    status = service.status()

    assert status.mux_source == "vr"  # reported honestly...
    assert status.available is False  # ...but never as usable
    assert "Startup idle reset unconfirmed" in (status.message or "")


def test_successful_idle_selection_clears_the_sticky_flag(startup_state):
    startup_state.mark_unconfirmed("4 attempts failed, last error: mux unavailable")
    arm = FakeMux("vr")
    service = make_service(MultiMuxParameterClient({"fr3": arm}), startup_state)
    assert service.status().available is False

    result = service.set_mode(ControlMode.IDLE)

    assert result.mode == ControlMode.IDLE
    assert result.available is True
    assert arm.source == "idle"
    assert startup_state.unconfirmed_reason is None
    assert service.status().available is True


def test_a_later_successful_reset_clears_the_sticky_flag(mux_env, startup_state):
    startup_state.mark_unconfirmed("4 attempts failed, last error: mux unavailable")
    mux_env(MOBILE)

    assert dependencies.reset_control_mux_to_idle(MagicMock()) is True

    assert startup_state.unconfirmed_reason is None
