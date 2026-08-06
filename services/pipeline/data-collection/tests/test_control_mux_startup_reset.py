"""The mux client and the startup idle-reset must follow the registry, not a constant.

Before this task ``get_control_mux`` built a single ``RosMuxParameterClient`` against
the hardcoded ``/fr3/control_source_mux``, and ``main``'s lifespan drove that one node
to idle. On a left/right deployment that node does not exist, so startup either armed
nothing or aborted the whole backend. Both now fan out over the registry's arms.
"""

from unittest.mock import MagicMock

import pytest

import dependencies

# Sibling test module, imported by bare name (pytest puts tests/ on sys.path).
from test_platform_service import make_registry

MOBILE = make_registry()  # arms: left, right
DROID = make_registry(arms=("fr3",), spine=False, base=False, inference=True)


class FakeRosMux:
    """Stand-in for RosMuxParameterClient, recording the node it was built for."""

    def __init__(self, robot_service, mux_node: str, fail: bool = False) -> None:
        self.robot_service = robot_service
        self.mux_node = mux_node
        self.fail = fail
        self.sets: list[str] = []

    def get_active_source(self) -> str:
        return "idle"

    def set_active_source(self, source: str) -> None:
        self.sets.append(source)
        if self.fail:
            raise RuntimeError(f"Control source mux service unavailable: {self.mux_node}")


@pytest.fixture
def mux_env(monkeypatch):
    """Install a fake ROS mux client factory and a clean process-wide mux singleton."""

    def _install(registry, failing_nodes: set[str] | None = None):
        failing = failing_nodes or set()
        # Insertion-ordered, so the keys are the nodes in construction order.
        clients: dict[str, FakeRosMux] = {}

        def factory(robot_service, mux_node):
            client = FakeRosMux(robot_service, mux_node, fail=mux_node in failing)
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


def test_startup_reset_drives_every_arm_to_idle(mux_env):
    clients = mux_env(MOBILE)

    dependencies.reset_control_mux_to_idle(MagicMock())

    assert clients["/left/control_source_mux"].sets == ["idle"]
    assert clients["/right/control_source_mux"].sets == ["idle"]


def test_startup_reset_degrades_instead_of_aborting_when_one_arm_is_unreachable(mux_env):
    """A lifespan exception is fatal to startup; one late mux must not take the app down."""
    clients = mux_env(MOBILE, failing_nodes={"/right/control_source_mux"})

    dependencies.reset_control_mux_to_idle(MagicMock())  # must not raise

    assert clients["/left/control_source_mux"].sets == ["idle"]  # healthy arm still idled
    assert clients["/right/control_source_mux"].sets == ["idle"]  # and the failing one attempted


def test_startup_reset_degrades_when_the_ros_node_is_not_connected(monkeypatch):
    """Building the clients raises on a degraded ROS start; startup still proceeds."""
    monkeypatch.setattr(dependencies, "_control_mux_instance", None, raising=False)
    monkeypatch.setattr(dependencies, "get_platform_registry", lambda: MOBILE)
    robot_service = MagicMock()
    robot_service.node = None

    dependencies.reset_control_mux_to_idle(robot_service)  # must not raise

    # Nothing was cached, so a later request retries the construction.
    assert dependencies._control_mux_instance is None
