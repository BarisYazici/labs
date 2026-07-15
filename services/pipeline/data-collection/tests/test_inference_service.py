"""Tests for per-target reachability on the inference config response."""

from unittest.mock import MagicMock

from configs.inference import InferenceConfig
from models.inference import InferenceTarget
from services.inference import InferenceService


class _FakeCache:
    """Deterministic stand-in for ReachabilityCache: no threads, no network."""

    def __init__(self, values: dict[str, bool]) -> None:
        self._values = values

    def get(self, key: str) -> bool:
        # Mirrors ReachabilityCache's pessimistic default before the first probe.
        return self._values.get(key, False)


def _make_service(values: dict[str, bool]) -> InferenceService:
    config = InferenceConfig(
        namespace="fr3",
        default_target="unit_remote",
        targets=[
            InferenceTarget(name="unit_remote", endpoint="ws://192.0.2.1:8765", type="remote"),
            InferenceTarget(name="unit_fake", endpoint="fake", type="local"),
        ],
    )
    service = InferenceService(config=config, robot_service=MagicMock())
    # Replace the real cache so tests never spawn probe threads or wait on TTLs.
    service._reachability = _FakeCache(values)  # type: ignore[assignment]
    return service


def test_config_local_target_is_always_reachable() -> None:
    service = _make_service(values={})
    fake = next(t for t in service.get_config().targets if t.name == "unit_fake")
    assert fake.reachable is True


def test_config_remote_target_reflects_cached_probe() -> None:
    service = _make_service(values={"unit_remote": True})
    remote = next(t for t in service.get_config().targets if t.name == "unit_remote")
    assert remote.reachable is True


def test_config_remote_target_pessimistic_before_first_probe() -> None:
    service = _make_service(values={})
    remote = next(t for t in service.get_config().targets if t.name == "unit_remote")
    assert remote.reachable is False


def test_config_does_not_mutate_target_registry() -> None:
    service = _make_service(values={"unit_remote": True})
    service.get_config()
    assert all(t.reachable is None for t in service.config.targets)
