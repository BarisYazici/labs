"""Tests for rrd_cache: per-episode convert-once caching + oldest-mtime eviction.

`get_or_convert` is exercised with a monkeypatched `convert_episode` (writing a small marker
file) -- no real MCAP-to-.rrd conversion runs in these tests, see `test_rrd_converter.py` for
that. `prune` is tested directly against real files on disk (mtimes/sizes are exactly what it
inspects).
"""

import asyncio
import os
import time
from pathlib import Path

import pytest

from configs.episode_viz import EpisodeVizConfig
from services import rrd_cache

EPISODE_A = "aaaaaaaa-0000-0000-0000-000000000000"
EPISODE_B = "bbbbbbbb-0000-0000-0000-000000000000"


def _write_rrd(path: Path, size: int, mtime: float) -> None:
    path.write_bytes(b"0" * size)
    os.utime(path, (mtime, mtime))


def _seed_episode(data_root: Path, episode_id: str) -> None:
    """Create a fake processed-episode dir so find_episode_mcap resolves `episode_id`."""
    mcap_dir = data_root / "processed_episodes" / "2026" / "07" / "10" / episode_id / "mcap"
    mcap_dir.mkdir(parents=True)
    (mcap_dir / "episode.mcap").touch()


# ---------------------------------------------------------------------------
# prune
# ---------------------------------------------------------------------------


def test_prune_keeps_newest_files_within_budget(tmp_path: Path) -> None:
    """Given 3 equal-size files over budget, the two oldest-mtime ones are evicted."""
    now = time.time()
    old = tmp_path / "old.rrd"
    mid = tmp_path / "mid.rrd"
    new = tmp_path / "new.rrd"
    _write_rrd(old, 100, now - 300)
    _write_rrd(mid, 100, now - 200)
    _write_rrd(new, 100, now - 100)

    rrd_cache.prune(tmp_path, cache_max_bytes=150)

    assert not old.exists()
    assert not mid.exists()
    assert new.exists()


def test_prune_never_deletes_the_keep_file_even_over_budget(tmp_path: Path) -> None:
    """The just-produced file is retained even if it alone exceeds the byte budget."""
    keep = tmp_path / "keep.rrd"
    _write_rrd(keep, 500, time.time() - 10)

    rrd_cache.prune(tmp_path, cache_max_bytes=10, keep=keep)

    assert keep.exists()


def test_prune_leaves_cache_alone_when_under_budget(tmp_path: Path) -> None:
    """Nothing is deleted when the total size is already within budget."""
    a = tmp_path / "a.rrd"
    _write_rrd(a, 10, time.time())

    rrd_cache.prune(tmp_path, cache_max_bytes=1_000)

    assert a.exists()


def test_prune_ignores_non_rrd_files(tmp_path: Path) -> None:
    """Only `*.rrd` files count toward the budget/eviction; other files are left untouched."""
    rrd = tmp_path / "a.rrd"
    other = tmp_path / "a.tmp"
    _write_rrd(rrd, 500, time.time() - 100)
    _write_rrd(other, 500, time.time() - 200)

    rrd_cache.prune(tmp_path, cache_max_bytes=1)

    assert not rrd.exists()
    assert other.exists()


# ---------------------------------------------------------------------------
# get_or_convert
# ---------------------------------------------------------------------------


def _config(tmp_path: Path, *, cache_max_bytes: int = 2 * 1024**3) -> EpisodeVizConfig:
    return EpisodeVizConfig(
        data_root=tmp_path / "data",
        cache_dir=tmp_path / "cache",
        cache_max_bytes=cache_max_bytes,
    )


def test_get_or_convert_raises_not_found_for_unknown_episode(tmp_path: Path) -> None:
    config = _config(tmp_path)

    with pytest.raises(rrd_cache.EpisodeNotFoundError):
        asyncio.run(rrd_cache.get_or_convert("does-not-exist", config))


def test_get_or_convert_converts_then_caches(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """First call converts (writes the marker file); the second call hits the cache untouched."""
    _seed_episode(tmp_path / "data", EPISODE_A)
    config = _config(tmp_path)

    calls: list[Path] = []

    def fake_convert(mcap_path: Path, urdf_assets_dir: Path, out_rrd: Path) -> None:
        calls.append(mcap_path)
        out_rrd.write_bytes(b"fake-rrd-bytes")

    monkeypatch.setattr(rrd_cache, "convert_episode", fake_convert)

    first = asyncio.run(rrd_cache.get_or_convert(EPISODE_A, config))
    assert first == config.cache_dir / f"{EPISODE_A}.rrd"
    assert first.read_bytes() == b"fake-rrd-bytes"
    assert len(calls) == 1

    second = asyncio.run(rrd_cache.get_or_convert(EPISODE_A, config))
    assert second == first
    assert len(calls) == 1, "second call must not re-convert"


def test_get_or_convert_never_serves_a_partial_file(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """A failing conversion leaves no `.rrd` (nor a stray `.tmp`) at the cache path."""
    _seed_episode(tmp_path / "data", EPISODE_A)
    config = _config(tmp_path)

    def failing_convert(mcap_path: Path, urdf_assets_dir: Path, out_rrd: Path) -> None:
        out_rrd.write_bytes(b"partial")  # simulate a conversion that wrote something, then blew up
        raise RuntimeError("boom")

    monkeypatch.setattr(rrd_cache, "convert_episode", failing_convert)

    with pytest.raises(RuntimeError, match="boom"):
        asyncio.run(rrd_cache.get_or_convert(EPISODE_A, config))

    out_path = config.cache_dir / f"{EPISODE_A}.rrd"
    assert not out_path.exists()
    assert list(config.cache_dir.glob("*.tmp")) == []


def test_get_or_convert_concurrent_requests_convert_once(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Two concurrent requests for the same episode id convert exactly once."""
    _seed_episode(tmp_path / "data", EPISODE_A)
    config = _config(tmp_path)

    call_count = 0

    def slow_convert(mcap_path: Path, urdf_assets_dir: Path, out_rrd: Path) -> None:
        nonlocal call_count
        call_count += 1
        time.sleep(0.1)  # widen the window so both requests are in flight concurrently
        out_rrd.write_bytes(b"fake-rrd-bytes")

    monkeypatch.setattr(rrd_cache, "convert_episode", slow_convert)

    async def _run() -> tuple[Path, Path]:
        return await asyncio.gather(
            rrd_cache.get_or_convert(EPISODE_A, config),
            rrd_cache.get_or_convert(EPISODE_A, config),
        )

    first, second = asyncio.run(_run())

    assert first == second
    assert call_count == 1


def test_get_or_convert_prunes_cache_after_conversion(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Converting a second episode evicts the first once the tiny budget is exceeded."""
    _seed_episode(tmp_path / "data", EPISODE_A)
    _seed_episode(tmp_path / "data", EPISODE_B)
    config = _config(tmp_path, cache_max_bytes=15)  # smaller than 2 files, bigger than 1

    def fake_convert(mcap_path: Path, urdf_assets_dir: Path, out_rrd: Path) -> None:
        out_rrd.write_bytes(b"0" * 10)

    monkeypatch.setattr(rrd_cache, "convert_episode", fake_convert)

    first = asyncio.run(rrd_cache.get_or_convert(EPISODE_A, config))
    assert first.exists()

    time.sleep(0.01)  # ensure a distinct, later mtime for the second file
    second = asyncio.run(rrd_cache.get_or_convert(EPISODE_B, config))

    assert second.exists()
    assert not first.exists(), "oldest-mtime episode should have been evicted"
