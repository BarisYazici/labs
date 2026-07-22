"""Bounded on-disk cache of converted .rrd files, keyed by episode id.

`get_or_convert` is the only entry point: it returns the cached `{cache_dir}/{episode_id}.rrd`
if present, otherwise converts (see `rrd_converter.convert_episode`) and caches it. Concurrent
requests for the SAME episode id (e.g. two browser tabs opening `/viewer/<id>` at once) convert
exactly once -- a per-episode `asyncio.Lock` serializes them, and the second waiter re-checks the
cache after acquiring the lock rather than converting again.

Conversion writes to a `.tmp` file in `cache_dir` first, then does an atomic same-filesystem
`rename` onto the final `{episode_id}.rrd` path -- a client can never observe (or the server
serve) a half-written .rrd. After every successful conversion, `prune` evicts oldest-mtime .rrd
files from `cache_dir` until the total size is back under `cache_max_bytes`, but it never deletes
the file that conversion just produced (even if that single file alone exceeds the budget --
that's a misconfiguration to fix, not something to paper over by deleting the file about to be
served).

The URDF assets directory follows the same convention as `rrd_converter`/`fr3_kinematics`: read
directly from the `FR3_ASSETS_DIR` env var (not part of `EpisodeVizConfig`), falling back to the
in-repo `assets/` dir produced by `scripts/fetch_urdf_assets.sh`.
"""

import asyncio
import logging
import os
import uuid
from pathlib import Path

from configs.episode_viz import EpisodeVizConfig
from services.episode_locator import find_episode_mcap
from services.rrd_converter import convert_episode

logger = logging.getLogger(__name__)

_SERVICE_ROOT = Path(__file__).resolve().parents[2]
_DEFAULT_URDF_ASSETS_DIR = _SERVICE_ROOT / "assets"

# One asyncio.Lock per episode id, created lazily. This dict grows for the life of the process
# (one entry per distinct episode ever requested) but each entry is a few dozen bytes -- fine for
# the scale of episodes a single deployment ever serves.
_locks: dict[str, asyncio.Lock] = {}
_locks_guard = asyncio.Lock()


class EpisodeNotFoundError(Exception):
    """Raised when no raw or processed MCAP exists on disk for the given episode id."""


def _urdf_assets_dir() -> Path:
    return Path(os.environ.get("FR3_ASSETS_DIR", _DEFAULT_URDF_ASSETS_DIR))


async def _lock_for(episode_id: str) -> asyncio.Lock:
    async with _locks_guard:
        return _locks.setdefault(episode_id, asyncio.Lock())


def prune(cache_dir: Path, cache_max_bytes: int, *, keep: Path | None = None) -> None:
    """Delete oldest-mtime `*.rrd` files in `cache_dir` until the total size <= `cache_max_bytes`.

    `keep` (if given) is never deleted, even if it alone exceeds the budget.

    Args:
        cache_dir: Directory holding cached `.rrd` files (non-`.rrd` files are ignored).
        cache_max_bytes: Total size budget for the cache.
        keep: A file to always retain (typically the one just produced), regardless of budget.
    """
    entries = [(p, p.stat().st_size, p.stat().st_mtime) for p in cache_dir.glob("*.rrd")]
    total = sum(size for _, size, _ in entries)
    victims = sorted((e for e in entries if e[0] != keep), key=lambda e: e[2])  # oldest mtime first

    for path, size, _mtime in victims:
        if total <= cache_max_bytes:
            break
        path.unlink(missing_ok=True)
        total -= size
        logger.info("evicted cached rrd %s (%d bytes) to stay under %d byte budget", path, size, cache_max_bytes)


async def get_or_convert(episode_id: str, config: EpisodeVizConfig) -> Path:
    """Return the cached `.rrd` for `episode_id`, converting it first if not already cached.

    Args:
        episode_id: Episode UUID (already validated by the caller -- this function does not
            re-validate the format, it just uses it as a cache key and locator lookup).
        config: Service config (`data_root`, `cache_dir`, `cache_max_bytes`).

    Returns:
        Path to `{config.cache_dir}/{episode_id}.rrd`.

    Raises:
        EpisodeNotFoundError: No raw or processed MCAP exists for `episode_id`.
        Exception: Whatever `rrd_converter.convert_episode` raises on conversion failure.
    """
    config.cache_dir.mkdir(parents=True, exist_ok=True)
    out_path = config.cache_dir / f"{episode_id}.rrd"
    if out_path.exists():
        # Rare benign race: concurrent prune can evict the file before the client opens it, yielding retryable failure.
        return out_path

    lock = await _lock_for(episode_id)
    async with lock:
        if out_path.exists():
            # Another request converted this episode while we were waiting for the lock.
            return out_path

        mcap_path = find_episode_mcap(config.data_root, episode_id)
        if mcap_path is None:
            raise EpisodeNotFoundError(episode_id)

        tmp_path = config.cache_dir / f".{episode_id}.{uuid.uuid4().hex}.rrd.tmp"
        try:
            await asyncio.to_thread(convert_episode, mcap_path, _urdf_assets_dir(), tmp_path)
            tmp_path.rename(out_path)  # atomic: same filesystem, same directory
        finally:
            tmp_path.unlink(missing_ok=True)  # no-op once renamed; cleans up a failed conversion

        prune(config.cache_dir, config.cache_max_bytes, keep=out_path)
        return out_path
