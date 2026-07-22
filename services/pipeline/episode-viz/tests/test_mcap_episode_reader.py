"""Tests for mcap_episode_reader.read_episode.

Two tiers:

1. Committed, unconditional fixture tests (`raw_episode_mcap` / `processed_episode_mcap` from
   conftest.py) -- these build small, schema-consistent synthetic MCAP files on every test run,
   so the FFMPEGPacket (raw, H.264) AND foxglove.CompressedVideo (processed) decode paths are
   always exercised, never silently skipped.
2. Real-bag integration tests, gated behind env vars so they skip cleanly when no recorded data
   is available: EPISODE_MCAP (raw bag) and EPISODE_PROCESSED_MCAP (processed bag, see
   test_mcap_episode_reader_processed.py).
"""

import os
from pathlib import Path

import numpy as np
import pytest
from conftest import (
    EXT_WRENCH_BASE_VALUES,
    EXT_WRENCH_VALUES,
    NUM_VIDEO_FRAMES,
    build_processed_episode_mcap,
)

from services.mcap_episode_reader import read_episode

EPISODE_MCAP = os.environ.get("EPISODE_MCAP")


def _is_monotonic(stamps: list[int]) -> bool:
    return all(a <= b for a, b in zip(stamps, stamps[1:], strict=False))


# ---------------------------------------------------------------------------
# Tier 1: committed synthetic fixtures (unconditional -- no env var needed)
# ---------------------------------------------------------------------------


def test_raw_fixture_joint_states_and_tau_ext_are_seven_wide(raw_episode_mcap: Path) -> None:
    """measured_joint_states and external_joint_torques are 7-DOF vectors with monotonic stamps."""
    episode = read_episode(raw_episode_mcap)

    assert episode.joint_states.stamps_ns, "joint_states has no samples"
    assert all(len(v) == 7 for v in episode.joint_states.values)
    assert _is_monotonic(episode.joint_states.stamps_ns)

    assert episode.tau_ext.stamps_ns, "tau_ext has no samples"
    assert all(len(v) == 7 for v in episode.tau_ext.values)
    assert _is_monotonic(episode.tau_ext.stamps_ns)


def test_raw_fixture_tau_ext_reads_effort_not_position(raw_episode_mcap: Path) -> None:
    """tau_ext must come from JointState.effort: the fixture puts nonzero values ONLY in
    .effort (mirroring the real franka_robot_state_broadcaster, which never fills .position on
    this topic) -- so this pins the reader against silently reverting to the .position bug."""
    episode = read_episode(raw_episode_mcap)

    assert episode.tau_ext.values, "tau_ext has no samples"
    expected = [[0.01 * j + 0.0001 * i for j in range(7)] for i in range(len(episode.tau_ext.values))]
    for actual, exp in zip(episode.tau_ext.values, expected, strict=True):
        assert actual == pytest.approx(exp)


def test_raw_fixture_ext_wrench_is_six_wide_with_expected_values(raw_episode_mcap: Path) -> None:
    """external_wrench_in_stiffness_frame parses into 6-wide [force_xyz, torque_xyz] samples
    matching the fixture's known values."""
    episode = read_episode(raw_episode_mcap)

    assert episode.ext_wrench.stamps_ns, "ext_wrench has no samples"
    assert all(len(v) == 6 for v in episode.ext_wrench.values)
    assert _is_monotonic(episode.ext_wrench.stamps_ns)
    for actual, expected in zip(episode.ext_wrench.values, EXT_WRENCH_VALUES, strict=True):
        assert actual == pytest.approx(expected)


def test_raw_fixture_gripper_present_with_monotonic_stamps(raw_episode_mcap: Path) -> None:
    """gripper joint_states are present with matching stamps/values lengths and monotonic stamps."""
    episode = read_episode(raw_episode_mcap)

    assert episode.gripper is not None
    assert episode.gripper.stamps_ns
    assert len(episode.gripper.stamps_ns) == len(episode.gripper.values)
    assert _is_monotonic(episode.gripper.stamps_ns)


def test_raw_fixture_has_three_camera_streams_with_h264_keyframes(raw_episode_mcap: Path) -> None:
    """All three cameras decode as per-frame h264 FFMPEGPacket streams with a keyframe each."""
    episode = read_episode(raw_episode_mcap)

    assert set(episode.cameras) == {"wrist", "exterior_1", "exterior_2"}

    for name, stream in episode.cameras.items():
        assert stream.codec == "h264", f"{name} should be h264 (raw FFMPEGPacket)"
        assert stream.packets, f"{name} has no packets"
        assert len(stream.packets) == len(stream.stamps_ns) == len(stream.keyframe_flags)
        assert all(isinstance(p, bytes) and len(p) > 0 for p in stream.packets), f"{name} has empty packet bytes"
        assert any(stream.keyframe_flags), f"{name} has no keyframe packet"
        assert _is_monotonic(stream.stamps_ns), f"{name} stamps are not monotonic"
        assert stream.topic.endswith("/ffmpeg")


def test_processed_fixture_joint_states_and_tau_ext_are_seven_wide(processed_episode_mcap: Path) -> None:
    """Robot-state topics are preserved verbatim by data-processor, so this holds for processed bags too."""
    episode = read_episode(processed_episode_mcap)

    assert episode.joint_states.stamps_ns
    assert all(len(v) == 7 for v in episode.joint_states.values)
    assert _is_monotonic(episode.joint_states.stamps_ns)

    assert episode.tau_ext.stamps_ns
    assert all(len(v) == 7 for v in episode.tau_ext.values)
    assert _is_monotonic(episode.tau_ext.stamps_ns)


def test_processed_fixture_ext_wrench_is_six_wide_with_expected_values(processed_episode_mcap: Path) -> None:
    """external_wrench_in_stiffness_frame is preserved verbatim by data-processor (like tau_ext),
    so this holds for processed bags too."""
    episode = read_episode(processed_episode_mcap)

    assert episode.ext_wrench.stamps_ns, "ext_wrench has no samples"
    assert all(len(v) == 6 for v in episode.ext_wrench.values)
    assert _is_monotonic(episode.ext_wrench.stamps_ns)
    for actual, expected in zip(episode.ext_wrench.values, EXT_WRENCH_VALUES, strict=True):
        assert actual == pytest.approx(expected)


# ---------------------------------------------------------------------------
# ext_wrench_base: recorded verbatim (base-frame topic present) vs derived (fallback via
# current_pose orientation, K-frame wrench rotated into base-frame axes).
# ---------------------------------------------------------------------------


def _rotate_ext_wrench_values_90deg_about_z(values: list[list[float]]) -> list[list[float]]:
    """Hand-computed expected rotation for QUAT_90_ABOUT_Z: [fx,fy,fz] -> [-fy,fx,fz]
    (Rz(90deg) = [[0,-1,0],[1,0,0],[0,0,1]]), applied identically to force and torque."""
    rotated = []
    for fx, fy, fz, tx, ty, tz in values:
        rotated.append([-fy, fx, fz, -ty, tx, tz])
    return rotated


def test_processed_fixture_with_base_topic_ext_wrench_base_matches_recorded_values(
    processed_episode_mcap_with_base_wrench: Path,
) -> None:
    """When the base-frame topic is present, ext_wrench_base is the recorded values verbatim --
    NOT the derived rotation, even though current_pose is present in the same bag too."""
    episode = read_episode(processed_episode_mcap_with_base_wrench)

    assert episode.ext_wrench_base.stamps_ns, "ext_wrench_base has no samples"
    assert all(len(v) == 6 for v in episode.ext_wrench_base.values)
    assert _is_monotonic(episode.ext_wrench_base.stamps_ns)
    for actual, expected in zip(episode.ext_wrench_base.values, EXT_WRENCH_BASE_VALUES, strict=True):
        assert actual == pytest.approx(expected)


def test_processed_fixture_fallback_ext_wrench_base_matches_hand_computed_rotation(
    processed_episode_mcap: Path,
) -> None:
    """Fallback path: no base-frame topic, but K-frame wrench + current_pose are both present
    (the default fixture) -- ext_wrench_base is DERIVED by rotating each K-frame sample with the
    (constant, 90deg-about-z) current_pose orientation. Pins the exact expected numbers."""
    episode = read_episode(processed_episode_mcap)

    expected = _rotate_ext_wrench_values_90deg_about_z(EXT_WRENCH_VALUES)
    assert episode.ext_wrench_base.stamps_ns, "ext_wrench_base has no samples (fallback should have derived it)"
    assert episode.ext_wrench_base.stamps_ns == episode.ext_wrench.stamps_ns
    for actual, exp in zip(episode.ext_wrench_base.values, expected, strict=True):
        assert actual == pytest.approx(exp)


def test_processed_fixture_fallback_ext_wrench_base_preserves_norms(processed_episode_mcap: Path) -> None:
    """Property check: rotating the expression axes must preserve each sample's force and
    torque norms exactly (a pure rotation changes no magnitudes)."""
    episode = read_episode(processed_episode_mcap)

    assert episode.ext_wrench_base.values, "ext_wrench_base has no samples"
    for k_values, o_values in zip(episode.ext_wrench.values, episode.ext_wrench_base.values, strict=True):
        force_k_norm = np.linalg.norm(k_values[:3])
        torque_k_norm = np.linalg.norm(k_values[3:])
        force_o_norm = np.linalg.norm(o_values[:3])
        torque_o_norm = np.linalg.norm(o_values[3:])
        assert force_o_norm == pytest.approx(force_k_norm, abs=1e-9)
        assert torque_o_norm == pytest.approx(torque_k_norm, abs=1e-9)


def test_processed_fixture_no_pose_no_base_ext_wrench_base_is_empty(
    processed_episode_mcap_no_pose_no_base: Path,
) -> None:
    """Neither the base-frame topic nor current_pose are present -> ext_wrench_base is empty
    (no silent guess)."""
    episode = read_episode(processed_episode_mcap_no_pose_no_base)

    assert episode.ext_wrench.stamps_ns, "sanity: K-frame ext_wrench should still be present"
    assert episode.ext_wrench_base.stamps_ns == []
    assert episode.ext_wrench_base.values == []


def test_processed_fixture_expands_h264_into_per_frame_packets(processed_episode_mcap: Path) -> None:
    """Each processed camera's whole-stream CompressedVideo is expanded to one packet per frame.

    Real processed bags on this deployment are packet-copied "h264" (ZED cameras publish
    pre-encoded FFMPEGPacket, so data-processor never re-encodes them). The single whole-stream
    message must be split into per-frame access units, each paired with a per-frame capture stamp
    from `reversibility_data`.
    """
    episode = read_episode(processed_episode_mcap)

    assert set(episode.cameras) == {"wrist", "exterior_1", "exterior_2"}

    for name, stream in episode.cameras.items():
        assert stream.codec == "h264", f"{name} should be h264 (packet-copied FFMPEGPacket)"
        # Per-frame expansion: many packets (one per frame), not a single whole-stream packet.
        assert len(stream.packets) == NUM_VIDEO_FRAMES, f"{name} was not expanded per-frame"
        assert len(stream.packets) == len(stream.stamps_ns) == len(stream.keyframe_flags)
        assert all(isinstance(p, bytes) and len(p) > 0 for p in stream.packets), f"{name} has empty packet bytes"
        assert stream.keyframe_flags[0] is True, f"{name} first frame should be a keyframe"
        assert sum(stream.keyframe_flags) >= 2, f"{name} should have several keyframes across GOPs"
        assert _is_monotonic(stream.stamps_ns), f"{name} stamps are not monotonic"
        assert stream.topic.endswith("/compressed_video")


def test_processed_av1_stream_raises_not_implemented(processed_episode_mcap_av1: Path) -> None:
    """AV1 processed streams can't be per-frame split yet -> fail loud, never guess.

    No AV1 processed bag exists on this deployment to validate an OBU splitter against (every real
    bag is packet-copied h264), so the reader refuses rather than emit misaligned frames.
    """
    with pytest.raises(NotImplementedError, match="av1"):
        read_episode(processed_episode_mcap_av1)


def test_processed_frame_stamp_count_mismatch_raises(tmp_path: Path) -> None:
    """If the split frame count != reversibility stamp count, fail loud (no silent misalignment)."""
    bag = build_processed_episode_mcap(
        tmp_path / "mismatch.mcap", reversibility_frame_count=NUM_VIDEO_FRAMES - 1
    )
    with pytest.raises(ValueError, match="mismatch"):
        read_episode(bag)


def test_processed_missing_reversibility_raises(tmp_path: Path) -> None:
    """A processed camera topic with no reversibility stamps is a hard error, not a log-time fallback."""
    bag = build_processed_episode_mcap(tmp_path / "no_rev.mcap", write_reversibility=False)
    with pytest.raises(ValueError, match="reversibility"):
        read_episode(bag)


# ---------------------------------------------------------------------------
# Tier 2: real raw-bag integration test (additional pass, skips cleanly if unset)
# ---------------------------------------------------------------------------

pytestmark_real_bag = pytest.mark.skipif(
    not EPISODE_MCAP,
    reason="EPISODE_MCAP env var not set; skipping real raw-bag integration test",
)


@pytestmark_real_bag
def test_real_raw_bag_joint_states_and_tau_ext_are_seven_wide() -> None:
    """Same assertions as the synthetic fixture test, but against a real recorded raw bag."""
    assert EPISODE_MCAP is not None
    episode = read_episode(Path(EPISODE_MCAP))

    assert episode.joint_states.stamps_ns, "joint_states has no samples"
    assert all(len(v) == 7 for v in episode.joint_states.values)
    assert _is_monotonic(episode.joint_states.stamps_ns)

    assert episode.tau_ext.stamps_ns, "tau_ext has no samples"
    assert all(len(v) == 7 for v in episode.tau_ext.values)
    assert _is_monotonic(episode.tau_ext.stamps_ns)
    assert any(any(v != 0.0 for v in sample) for sample in episode.tau_ext.values), (
        "tau_ext is all-zero -- likely still reading .position instead of .effort"
    )


@pytestmark_real_bag
def test_real_raw_bag_ext_wrench_is_six_wide() -> None:
    assert EPISODE_MCAP is not None
    episode = read_episode(Path(EPISODE_MCAP))

    assert episode.ext_wrench.stamps_ns, "ext_wrench has no samples"
    assert all(len(v) == 6 for v in episode.ext_wrench.values)
    assert _is_monotonic(episode.ext_wrench.stamps_ns)


@pytestmark_real_bag
def test_real_raw_bag_gripper_present_with_monotonic_stamps() -> None:
    assert EPISODE_MCAP is not None
    episode = read_episode(Path(EPISODE_MCAP))

    assert episode.gripper is not None
    assert episode.gripper.stamps_ns, "gripper has no samples"
    assert len(episode.gripper.stamps_ns) == len(episode.gripper.values)
    assert _is_monotonic(episode.gripper.stamps_ns)


@pytestmark_real_bag
def test_real_raw_bag_has_three_camera_streams_with_keyframes() -> None:
    assert EPISODE_MCAP is not None
    episode = read_episode(Path(EPISODE_MCAP))

    assert set(episode.cameras) == {"wrist", "exterior_1", "exterior_2"}

    for name, stream in episode.cameras.items():
        assert stream.codec == "h264"
        assert stream.packets, f"{name} has no packets"
        assert len(stream.packets) == len(stream.stamps_ns) == len(stream.keyframe_flags)
        assert all(isinstance(p, bytes) and len(p) > 0 for p in stream.packets), f"{name} has empty packet bytes"
        assert any(stream.keyframe_flags), f"{name} has no keyframe packet"
        assert _is_monotonic(stream.stamps_ns), f"{name} stamps are not monotonic"
