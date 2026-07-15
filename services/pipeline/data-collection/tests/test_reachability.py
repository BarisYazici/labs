import time
from collections.abc import Callable

from services.reachability import ReachabilityCache, parse_endpoint


def _wait_until(predicate: Callable[[], bool], timeout: float = 1.0) -> None:
    deadline = time.monotonic() + timeout
    while not predicate() and time.monotonic() < deadline:
        time.sleep(0.01)
    assert predicate()


def test_parse_endpoint_ws_with_port() -> None:
    assert parse_endpoint("ws://policy.example.com:8765") == ("policy.example.com", 8765)


def test_parse_endpoint_wss_defaults_to_443() -> None:
    assert parse_endpoint("wss://policy.example.com") == ("policy.example.com", 443)


def test_parse_endpoint_bare_host_defaults_to_80() -> None:
    assert parse_endpoint("policy.example.com") == ("policy.example.com", 80)


def test_first_get_is_pessimistic_then_converges() -> None:
    calls: list[str] = []
    cache = ReachabilityCache(probe=lambda k: (calls.append(k), True)[1], ttl_s=60.0)
    assert cache.get("remote") is False          # request path never probes inline
    _wait_until(lambda: cache.get("remote") is True)
    assert calls == ["remote"]                    # fresh value -> no re-probe


def test_probe_exception_is_cached_as_false() -> None:
    def boom(_key: str) -> bool:
        raise OSError("network down")
    cache = ReachabilityCache(probe=boom, ttl_s=60.0)
    cache.get("remote")
    time.sleep(0.05)
    assert cache.get("remote") is False


def test_slow_probe_never_blocks_get() -> None:
    def slow(_key: str) -> bool:
        time.sleep(0.5)
        return True
    cache = ReachabilityCache(probe=slow, ttl_s=60.0)
    t0 = time.monotonic()
    cache.get("remote")
    assert time.monotonic() - t0 < 0.05
