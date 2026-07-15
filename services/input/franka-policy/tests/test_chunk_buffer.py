import os
import sys

import numpy as np
import pytest

# Make the package importable without an installed/colcon build, so the suite
# runs standalone (`python -m pytest tests/test_chunk_buffer.py`). chunk_buffer
# is pure Python (numpy only) — no ROS/scipy needed.
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from franka_policy.chunk_buffer import ChunkBuffer


def _chunk(n):
    # n distinct (i, ...) rows so pop() ordering is observable.
    return np.stack([np.full(7, float(i), dtype=np.float32) for i in range(n)])


def test_pop_empty_returns_none():
    buf = ChunkBuffer()
    assert buf.pop() is None
    # Empty buffer is always "starving" -> must refill.
    assert buf.fill_fraction() == 0.0
    assert buf.should_refill(0.5) is True


def test_push_then_pop_in_order():
    buf = ChunkBuffer()
    buf.push(_chunk(3))
    a0 = buf.pop()
    a1 = buf.pop()
    a2 = buf.pop()
    assert a0 is not None and a0.shape == (7,)
    assert np.allclose(a0, 0.0) and np.allclose(a1, 1.0) and np.allclose(a2, 2.0)
    # Drained -> underrun -> None (the tick HOLDs on this).
    assert buf.pop() is None


def test_pop_returns_copy_not_view():
    buf = ChunkBuffer()
    buf.push(_chunk(2))
    a = buf.pop()
    a[0] = 999.0
    # Mutating the popped action must not corrupt the stored chunk.
    b = buf.pop()
    assert np.allclose(b, 1.0)


def test_fill_fraction_decreases_per_pop():
    buf = ChunkBuffer()
    buf.push(_chunk(4))
    assert buf.fill_fraction() == 1.0
    buf.pop()
    assert buf.fill_fraction() == pytest.approx(0.75)
    buf.pop()
    assert buf.fill_fraction() == pytest.approx(0.5)
    buf.pop(); buf.pop()
    assert buf.fill_fraction() == 0.0


def test_push_resets_cursor_and_horizon():
    buf = ChunkBuffer()
    buf.push(_chunk(4))
    buf.pop(); buf.pop(); buf.pop()
    assert buf.fill_fraction() == pytest.approx(0.25)
    # A fresh (shorter) chunk replaces the old one and resets the cursor.
    buf.push(_chunk(2))
    assert buf.fill_fraction() == 1.0
    assert np.allclose(buf.pop(), 0.0)


def test_clear_empties_buffer():
    buf = ChunkBuffer()
    buf.push(_chunk(3))
    buf.clear()
    assert buf.pop() is None
    assert buf.fill_fraction() == 0.0
    assert buf.should_refill(0.5) is True


def test_should_refill_chunked_async_threshold_half():
    # chunked_async (default): re-infer once the buffer drops BELOW the threshold.
    buf = ChunkBuffer()
    buf.push(_chunk(4))
    assert buf.should_refill(0.5) is False           # full (1.0)
    buf.pop()
    assert buf.should_refill(0.5) is False            # 0.75 >= 0.5
    buf.pop()
    assert buf.should_refill(0.5) is False            # exactly 0.5 is NOT below
    buf.pop()
    assert buf.should_refill(0.5) is True             # 0.25 < 0.5 -> refill


def test_should_refill_per_step_threshold_one():
    # per_step: threshold 1.0 -> any consumed action drops below full -> refill
    # every tick (DROID temporal-ensembling cadence, now the default — A1).
    buf = ChunkBuffer()
    buf.push(_chunk(4))
    assert buf.should_refill(1.0) is False            # just filled -> full
    buf.pop()
    assert buf.should_refill(1.0) is True             # 0.75 < 1.0 -> refill now


def test_per_step_refills_after_every_consumed_action():
    # A1: with per_step's threshold 1.0 EVERY consumed action leaves the buffer
    # below full, so should_refill is True after each pop until a fresh push. This
    # is the per-tick re-inference contract the inference worker gates on.
    buf = ChunkBuffer()
    buf.push(_chunk(3))
    assert buf.should_refill(1.0) is False            # full immediately after push
    for _ in range(3):
        buf.pop()
        assert buf.should_refill(1.0) is True         # drained below full -> refill
    # A fresh full chunk again suppresses the refill until the next pop.
    buf.push(_chunk(3))
    assert buf.should_refill(1.0) is False


def test_push_rejects_wrong_shape():
    buf = ChunkBuffer()
    with pytest.raises(ValueError):
        buf.push(np.zeros((4, 6), dtype=np.float32))   # not 7-wide
    with pytest.raises(ValueError):
        buf.push(np.zeros(7, dtype=np.float32))        # not 2-D (N,7)


def test_accepts_rot6d_dim_10_chunk():
    # action_dim=10 (rot6d): a (N,10) chunk is accepted and pops 10-wide rows.
    buf = ChunkBuffer(action_dim=10)
    buf.push(np.zeros((5, 10), dtype=np.float32))
    row = buf.pop()
    assert row is not None and row.shape == (10,)


def test_dim_10_buffer_rejects_dim_7_chunk():
    buf = ChunkBuffer(action_dim=10)
    with pytest.raises(ValueError):
        buf.push(np.zeros((4, 7), dtype=np.float32))   # wrong width for this buffer


def test_default_dim_is_7_for_back_compat():
    buf = ChunkBuffer()
    with pytest.raises(ValueError):
        buf.push(np.zeros((4, 10), dtype=np.float32))  # default still expects 7
