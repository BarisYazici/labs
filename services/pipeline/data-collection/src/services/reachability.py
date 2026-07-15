"""Cached, non-blocking reachability probing for inference targets."""

from __future__ import annotations

import socket
import threading
import time
from collections.abc import Callable
from urllib.parse import urlparse

_PROBE_TIMEOUT_S = 0.25
_DEFAULT_TTL_S = 5.0


def parse_endpoint(endpoint: str) -> tuple[str | None, int | None]:
    """Parse a ws/wss/tcp endpoint into (host, port) with scheme-default ports."""
    parsed = urlparse(endpoint if "://" in endpoint else f"tcp://{endpoint}")
    host = parsed.hostname
    if host is None:
        return None, None
    port = parsed.port
    if port is None:
        port = 443 if parsed.scheme == "wss" else 80
    return host, port


def probe_tcp(host: str, port: int, timeout: float = _PROBE_TIMEOUT_S) -> bool:
    """Single short-timeout TCP connect; True iff it succeeds."""
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


class ReachabilityCache:
    """TTL cache over a blocking probe; refreshes in a daemon thread.

    ``get()`` never touches the network: it returns the cached value
    (pessimistic ``False`` before the first probe lands) and, when the entry
    is stale, spawns at most one background refresh per key.
    """

    def __init__(self, probe: Callable[[str], bool], ttl_s: float = _DEFAULT_TTL_S) -> None:
        """Initialize the cache with a probe function and a staleness TTL."""
        self._probe = probe
        self._ttl_s = ttl_s
        self._lock = threading.Lock()
        self._values: dict[str, bool] = {}
        self._checked_at: dict[str, float] = {}
        self._in_flight: set[str] = set()

    def get(self, key: str) -> bool:
        """Return the cached reachability for ``key``, refreshing async if stale."""
        now = time.monotonic()
        with self._lock:
            value = self._values.get(key, False)
            checked_at = self._checked_at.get(key)
            stale = checked_at is None or (now - checked_at) >= self._ttl_s
            if stale and key not in self._in_flight:
                self._in_flight.add(key)
                threading.Thread(target=self._refresh, args=(key,), daemon=True).start()
        return value

    def _refresh(self, key: str) -> None:
        try:
            value = self._probe(key)
        except Exception:
            value = False
        with self._lock:
            self._values[key] = value
            self._checked_at[key] = time.monotonic()
            self._in_flight.discard(key)
