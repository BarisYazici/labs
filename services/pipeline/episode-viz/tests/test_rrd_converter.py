"""Tests for rrd_converter.convert_episode (MCAP -> .rrd with baked-in blueprint).

Two tiers, mirroring the mcap_episode_reader tests:

1. Committed synthetic fixture (`processed_episode_mcap` from conftest.py) + the fetched FR3
   URDF assets -- unconditional (skipped ONLY if the URDF assets cannot be produced, never
   behind an opt-in env var). Exercises the full conversion: FK-driven robot transforms,
   H.264 packet passthrough, tau_ext/gripper scalars, blueprint.
2. Real processed-bag integration test, gated behind EPISODE_PROCESSED_MCAP (skips cleanly
   when no recorded data is available). Additionally asserts the output size stays < 2x the
   input MCAP and reports conversion wall time.

Read-back: rerun-sdk 0.34.1 ships no `rr.dataframe` module (that API lives behind the server/
catalog stack now), so the tests verify the produced .rrd with the bundled rerun CLI
(`python -m rerun rrd verify` / `rrd print -v`), which decodes every chunk and prints one line
per chunk including its entity path -- enough to assert the full entity layout headlessly.
"""

import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest

from services.rrd_converter import (
    FORCE_ARROW_COLOR_MAX_N,
    FORCE_ARROW_DEADBAND_N,
    FORCE_ARROW_SCALE_M_PER_N,
    _approx_width_from_knuckle_angle,
    _force_arrow_color,
    _force_arrow_vector,
    _knuckle_angle,
    convert_episode,
    video_codec_for,
)

_SERVICE_ROOT = Path(__file__).resolve().parents[1]
_FETCH_SCRIPT = _SERVICE_ROOT / "scripts" / "fetch_urdf_assets.sh"

EPISODE_PROCESSED_MCAP = os.environ.get("EPISODE_PROCESSED_MCAP")

# Every entity path the converter must produce, per the task brief's logging layout.
EXPECTED_LINK_ENTITIES = [f"/robot/fr3_link{i}" for i in range(8)] + [
    "/robot/fr3_hand",
    "/robot/fr3_leftfinger",
    "/robot/fr3_rightfinger",
]
EXPECTED_CAMERA_ENTITIES = ["/cameras/wrist", "/cameras/exterior_1", "/cameras/exterior_2"]
EXPECTED_EXT_WRENCH_ENTITIES = [
    f"/plots/ext_wrench/{component}"
    for component in ("force_x", "force_y", "force_z", "torque_x", "torque_y", "torque_z")
]
EXPECTED_EXT_WRENCH_BASE_ENTITIES = [
    f"/plots/ext_wrench_base/{component}"
    for component in ("force_x", "force_y", "force_z", "torque_x", "torque_y", "torque_z")
]
EXPECTED_PLOT_ENTITIES = (
    [f"/plots/tau_ext/joint{j}" for j in range(1, 8)]
    + EXPECTED_EXT_WRENCH_ENTITIES
    + EXPECTED_EXT_WRENCH_BASE_ENTITIES
    + ["/plots/gripper/knuckle_angle_rad"]
)
EXPECTED_CONTACT_FORCE_ENTITY = "/robot/contact_force"


@pytest.fixture(scope="module")
def urdf_assets_dir() -> Path:
    """Directory holding fr3.urdf + meshes; produced by the fetch script if absent."""
    assets = Path(os.environ.get("FR3_ASSETS_DIR", _SERVICE_ROOT / "assets"))
    if not (assets / "fr3.urdf").exists():
        try:
            subprocess.run(
                ["bash", str(_FETCH_SCRIPT), str(assets)],
                check=True,
                capture_output=True,
                timeout=300,
            )
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired, OSError) as exc:
            pytest.skip(f"FR3 assets unavailable and fetch failed (no network?): {exc}")
    if not (assets / "fr3.urdf").exists():
        pytest.skip("FR3 assets could not be produced")
    return assets


def _rrd_print(rrd_path: Path, verbosity: str = "-v") -> str:
    """Decode the .rrd with the bundled rerun CLI; returns the per-chunk summary text.

    `-v` prints one line per chunk with its entity path and fully-qualified data columns;
    `-vv` additionally prints chunk metadata headers, which include each chunk's index
    (timeline) name -- the only verbosity that surfaces timeline names.
    """
    result = subprocess.run(
        [sys.executable, "-m", "rerun", "rrd", "print", verbosity, str(rrd_path)],
        check=True,
        capture_output=True,
        text=True,
        timeout=120,
    )
    return result.stdout


def _rrd_verify(rrd_path: Path) -> None:
    """Fail the test if the rerun CLI cannot fully decode the .rrd."""
    subprocess.run(
        [sys.executable, "-m", "rerun", "rrd", "verify", str(rrd_path)],
        check=True,
        capture_output=True,
        timeout=120,
    )


def _assert_expected_entities(printed: str) -> None:
    for entity in (
        EXPECTED_LINK_ENTITIES
        + EXPECTED_CAMERA_ENTITIES
        + EXPECTED_PLOT_ENTITIES
        + [EXPECTED_CONTACT_FORCE_ENTITY]
    ):
        assert f" {entity} " in printed, f"entity {entity} missing from .rrd"


# ---------------------------------------------------------------------------
# Tier 1: committed synthetic fixture (unconditional -- no env var needed)
# ---------------------------------------------------------------------------


@pytest.fixture(scope="module")
def synthetic_rrd(tmp_path_factory, urdf_assets_dir: Path) -> tuple[Path, str]:
    """Convert the synthetic processed fixture once per module; return (rrd_path, print output)."""
    # Module-scoped, so build the fixture bag directly rather than via the
    # function-scoped conftest fixture.
    from conftest import build_processed_episode_mcap

    tmp = tmp_path_factory.mktemp("rrd_converter")
    mcap_path = build_processed_episode_mcap(tmp / "processed_episode.mcap")
    out_rrd = tmp / "episode.rrd"
    convert_episode(mcap_path, urdf_assets_dir, out_rrd)
    return out_rrd, _rrd_print(out_rrd)


def test_convert_writes_readable_rrd(synthetic_rrd: tuple[Path, str]) -> None:
    """The output .rrd exists, is non-empty, and fully decodes with the rerun CLI."""
    out_rrd, _printed = synthetic_rrd
    assert out_rrd.exists()
    assert out_rrd.stat().st_size > 0
    _rrd_verify(out_rrd)


def test_convert_logs_all_expected_entity_paths(synthetic_rrd: tuple[Path, str]) -> None:
    """Robot links, camera streams, and scalar plots all land at the brief's entity paths."""
    _out_rrd, printed = synthetic_rrd
    _assert_expected_entities(printed)


def test_convert_uses_capture_time_timeline(synthetic_rrd: tuple[Path, str]) -> None:
    """Every temporal chunk is indexed on the single shared `capture_time` timeline."""
    out_rrd, _printed = synthetic_rrd
    headers = _rrd_print(out_rrd, verbosity="-vv")
    assert "index_name: capture_time" in headers
    # One shared timeline for all DATA chunks: every indexed Transform3D/VideoStream/Scalars
    # chunk is on capture_time only (the blueprint store baked into the same .rrd legitimately
    # uses its own `blueprint`/`log_time` indexes, so those are exempt).
    data_archetypes = ("archetype: Transform3D", "archetype: VideoStream", "archetype: Scalars")
    for line in headers.splitlines():
        if "index_name:" in line and any(a in line for a in data_archetypes):
            assert "index_name: capture_time" in line, line
            assert "index_name: log_time" not in line, line


def test_convert_camera_chunks_carry_video_samples(synthetic_rrd: tuple[Path, str]) -> None:
    """Cameras carry a static VideoStream codec declaration plus per-frame encoded samples."""
    _out_rrd, printed = synthetic_rrd
    for entity in EXPECTED_CAMERA_ENTITIES:
        assert f"{entity}@VideoStream:codec" in printed, f"{entity} missing static codec"
        assert f"{entity}@VideoStream:sample" in printed, f"{entity} missing encoded samples"


def test_convert_robot_links_carry_meshes_and_transforms(synthetic_rrd: tuple[Path, str]) -> None:
    """Each link gets a static Asset3D mesh; movable links get per-sample Transform3D chunks."""
    _out_rrd, printed = synthetic_rrd
    assert "/robot/fr3_link0@Asset3D:blob" in printed
    assert "/robot/fr3_hand@Asset3D:blob" in printed
    assert "/robot/fr3_link1@Transform3D:translation" in printed
    assert "/robot/fr3_leftfinger@Transform3D:translation" in printed


def test_video_codec_mapping_fails_loud_on_unknown() -> None:
    """codec strings map h264->H264 and av1->AV1; anything else is a hard error, never a guess."""
    import rerun as rr

    assert video_codec_for("h264") == rr.VideoCodec.H264
    assert video_codec_for("av1") == rr.VideoCodec.AV1
    with pytest.raises(ValueError, match="vp9"):
        video_codec_for("vp9")


def test_convert_gripper_plot_uses_knuckle_angle_entity(synthetic_rrd: tuple[Path, str]) -> None:
    """The raw-angle plot lands at plots/gripper/knuckle_angle_rad, not the old .../width path."""
    _out_rrd, printed = synthetic_rrd
    assert "/plots/gripper/knuckle_angle_rad@Scalars:scalars" in printed
    assert "/plots/gripper/width" not in printed


def test_convert_logs_ext_wrench_scalar_entities(synthetic_rrd: tuple[Path, str]) -> None:
    """All 6 ext_wrench components are logged as Scalars series (force/torque x/y/z)."""
    _out_rrd, printed = synthetic_rrd
    for entity in EXPECTED_EXT_WRENCH_ENTITIES:
        assert f"{entity}@Scalars:scalars" in printed, f"{entity} missing from .rrd"


def test_convert_logs_ext_wrench_base_scalar_entities(synthetic_rrd: tuple[Path, str]) -> None:
    """All 6 ext_wrench_base components are logged as Scalars series (force/torque x/y/z).

    The synthetic fixture has no recorded base-frame topic, so this exercises the DERIVED
    (current_pose-rotated) path end-to-end through the converter.
    """
    _out_rrd, printed = synthetic_rrd
    for entity in EXPECTED_EXT_WRENCH_BASE_ENTITIES:
        assert f"{entity}@Scalars:scalars" in printed, f"{entity} missing from .rrd"


def test_convert_tau_ext_and_stiffness_wrench_still_logged_but_blueprint_prefers_base_frame(
    synthetic_rrd: tuple[Path, str],
) -> None:
    """tau_ext and the stiffness-frame ext_wrench stay in the .rrd data (selectable manually)
    even though the default blueprint layout now shows ext_wrench_base instead -- see
    replay_blueprint.py.

    The rerun CLI's `rrd print` doesn't surface view names (they're Utf8 blueprint field values,
    not chunk/entity-path text), so check the view name directly in the raw .rrd bytes instead.
    """
    out_rrd, printed = synthetic_rrd
    for j in range(1, 8):
        assert f"/plots/tau_ext/joint{j}@Scalars:scalars" in printed
    for entity in EXPECTED_EXT_WRENCH_ENTITIES:
        assert f"{entity}@Scalars:scalars" in printed

    raw = out_rrd.read_bytes()
    assert "External wrench".encode() in raw
    assert "base frame".encode() in raw
    assert "External joint torques".encode() not in raw


# ---------------------------------------------------------------------------
# Contact-force arrow: ext_wrench_base rendered as an Arrows3D glyph anchored at the FK TCP
# (robot/fr3_hand_tcp), NOT current_pose (known rigid offset from FK -- see rrd_converter's
# module docstring). Color/deadband are pure module-level helpers, unit-tested directly below;
# the converter-level tests check the entity lands in (or is cleanly absent from) the .rrd.
# ---------------------------------------------------------------------------


def test_force_arrow_color_at_zero_is_green() -> None:
    """0 N maps to the low end of the ramp (0, 200, 0), full alpha."""
    assert _force_arrow_color(0.0) == (0, 200, 0, 255)


def test_force_arrow_color_at_and_above_max_is_red() -> None:
    """FORCE_ARROW_COLOR_MAX_N (and anything above it, clamped) maps to (220, 0, 0)."""
    assert _force_arrow_color(FORCE_ARROW_COLOR_MAX_N) == (220, 0, 0, 255)
    assert _force_arrow_color(FORCE_ARROW_COLOR_MAX_N * 5) == (220, 0, 0, 255)


def test_force_arrow_color_midpoint_is_reddish_orange() -> None:
    """Halfway up the ramp: green and red channels both partway, i.e. a reddish-orange."""
    r, g, b, a = _force_arrow_color(FORCE_ARROW_COLOR_MAX_N / 2)
    assert r == pytest.approx(110, abs=1)
    assert g == pytest.approx(100, abs=1)
    assert b == 0
    assert a == 255
    # More red than green at the midpoint (110 > 100) -- reddish, not yellow-green.
    assert r > g


def test_force_arrow_vector_below_deadband_is_zero_length() -> None:
    """Any force under FORCE_ARROW_DEADBAND_N collapses to a zero vector (entity stays present,
    arrow invisible), not omitted."""
    tiny = (FORCE_ARROW_DEADBAND_N * 0.5, 0.0, 0.0)
    assert np.allclose(_force_arrow_vector(tiny), [0.0, 0.0, 0.0])


def test_force_arrow_vector_above_deadband_is_scaled() -> None:
    """A force above the deadband scales by FORCE_ARROW_SCALE_M_PER_N, direction preserved."""
    force = (3.0, -4.0, 0.0)  # magnitude 5 N, well above the 0.5 N deadband
    vector = _force_arrow_vector(force)
    assert np.allclose(vector, np.asarray(force) * FORCE_ARROW_SCALE_M_PER_N)


def test_convert_logs_contact_force_arrow_entity(synthetic_rrd: tuple[Path, str]) -> None:
    """The synthetic fixture has (derived) ext_wrench_base + joint_states, so the arrow logs."""
    _out_rrd, printed = synthetic_rrd
    assert f"{EXPECTED_CONTACT_FORCE_ENTITY}@Arrows3D:vectors" in printed
    assert f"{EXPECTED_CONTACT_FORCE_ENTITY}@Arrows3D:origins" in printed
    assert f"{EXPECTED_CONTACT_FORCE_ENTITY}@Arrows3D:colors" in printed


def test_convert_without_wrench_data_skips_arrow_cleanly(tmp_path: Path, urdf_assets_dir: Path) -> None:
    """No current_pose and no recorded base-frame topic -> ext_wrench_base is empty -> the
    arrow block no-ops instead of breaking the conversion."""
    from conftest import build_processed_episode_mcap

    mcap_path = build_processed_episode_mcap(tmp_path / "no_wrench.mcap", write_current_pose=False)
    out_rrd = tmp_path / "no_wrench.rrd"

    convert_episode(mcap_path, urdf_assets_dir, out_rrd)  # must not raise

    _rrd_verify(out_rrd)
    printed = _rrd_print(out_rrd)
    assert f"{EXPECTED_CONTACT_FORCE_ENTITY}@Arrows3D" not in printed
    # The rest of the conversion still happened normally.
    assert "/robot/fr3_link1@Transform3D:translation" in printed


# ---------------------------------------------------------------------------
# Gripper: Robotiq 2F-85 knuckle-angle handling (ground truth, see task-4-report.md
# "Gripper width fix round"). `/fr3/follower/gripper/joint_states` carries ONE revolute
# knuckle angle in radians (0 = open, ~0.8 = closed) -- it is NOT a Franka Hand finger
# position in metres. The raw angle is logged unconverted; only the FK finger animation
# uses a documented linear approximation (see docs/design/episode-replay-viewer.md
# "Gripper caveat").
# ---------------------------------------------------------------------------


def test_knuckle_angle_extracts_single_value() -> None:
    """A well-formed 1-entry gripper sample yields its raw angle, unconverted."""
    assert _knuckle_angle([0.42]) == pytest.approx(0.42)


@pytest.mark.parametrize("arity", [0, 2, 3])
def test_knuckle_angle_arity_check_fails_loud(arity: int) -> None:
    """Any arity other than exactly 1 raises ValueError naming the actual arity."""
    sample = [0.1] * arity
    with pytest.raises(ValueError, match=str(arity)):
        _knuckle_angle(sample)


def test_approx_width_from_knuckle_angle_typical_value() -> None:
    """Mid-range angle: width = 0.085 * (1 - angle/0.8), the documented linear approximation."""
    angle = 0.4
    expected = 0.085 * (1.0 - angle / 0.8)
    assert _approx_width_from_knuckle_angle(angle) == pytest.approx(expected)


def test_approx_width_from_knuckle_angle_clamps_at_bounds() -> None:
    """Fully open (0 rad) clamps to 0.08 m (the FK's max total width); closed (>=0.8) clamps to 0."""
    assert _approx_width_from_knuckle_angle(0.0) == pytest.approx(0.08)  # 0.085 clamped down
    assert _approx_width_from_knuckle_angle(0.8) == pytest.approx(0.0)
    assert _approx_width_from_knuckle_angle(1.2) == pytest.approx(0.0)  # past full-closed, still 0


def test_gripper_knuckle_angles_match_fixture_raw_values(processed_episode_mcap: Path) -> None:
    """The values that would be logged to plots/gripper/knuckle_angle_rad equal the fixture's
    raw angles exactly (magnitude pin) -- no unit conversion applied to the raw plot."""
    from conftest import GRIPPER_ANGLES

    from services.mcap_episode_reader import read_episode

    episode = read_episode(processed_episode_mcap)
    assert episode.gripper is not None
    angles = [_knuckle_angle(v) for v in episode.gripper.values]
    assert angles == pytest.approx(GRIPPER_ANGLES)


def test_ext_wrench_values_match_fixture_raw_values(processed_episode_mcap: Path) -> None:
    """The values that would be logged to plots/ext_wrench/* equal the fixture's known
    force/torque samples exactly (magnitude pin) -- no unit conversion applied."""
    from conftest import EXT_WRENCH_VALUES

    from services.mcap_episode_reader import read_episode

    episode = read_episode(processed_episode_mcap)
    for actual, expected in zip(episode.ext_wrench.values, EXT_WRENCH_VALUES, strict=True):
        assert actual == pytest.approx(expected)


def test_ext_wrench_base_values_match_fixture_recorded_values_when_topic_present(
    processed_episode_mcap_with_base_wrench: Path,
) -> None:
    """The values that would be logged to plots/ext_wrench_base/* equal the fixture's recorded
    base-frame samples verbatim when the base-frame topic is present (no rotation applied)."""
    from conftest import EXT_WRENCH_BASE_VALUES

    from services.mcap_episode_reader import read_episode

    episode = read_episode(processed_episode_mcap_with_base_wrench)
    for actual, expected in zip(episode.ext_wrench_base.values, EXT_WRENCH_BASE_VALUES, strict=True):
        assert actual == pytest.approx(expected)


# ---------------------------------------------------------------------------
# Tier 2: real processed-bag integration test (skips cleanly if unset)
# ---------------------------------------------------------------------------

pytestmark_real_bag = pytest.mark.skipif(
    not EPISODE_PROCESSED_MCAP,
    reason="EPISODE_PROCESSED_MCAP env var not set; skipping real processed-bag integration test",
)


@pytestmark_real_bag
def test_real_processed_bag_converts_small_and_readable(
    tmp_path: Path, urdf_assets_dir: Path, capsys: pytest.CaptureFixture
) -> None:
    """Full conversion of a real episode: readable .rrd, < 2x MCAP size, wall time reported."""
    assert EPISODE_PROCESSED_MCAP is not None
    mcap_path = Path(EPISODE_PROCESSED_MCAP)
    out_rrd = tmp_path / "episode.rrd"

    start = time.perf_counter()
    convert_episode(mcap_path, urdf_assets_dir, out_rrd)
    wall_s = time.perf_counter() - start

    mcap_size = mcap_path.stat().st_size
    rrd_size = out_rrd.stat().st_size
    # Wall time is part of the acceptance evidence -- always show it, even on pass.
    with capsys.disabled():
        print(
            f"\n[rrd_converter] real episode: mcap={mcap_size / 1e6:.1f} MB -> "
            f"rrd={rrd_size / 1e6:.1f} MB in {wall_s:.2f}s"
        )

    assert rrd_size > 0
    assert rrd_size < 2 * mcap_size, f"rrd {rrd_size} is >= 2x mcap {mcap_size}"

    _rrd_verify(out_rrd)
    printed = _rrd_print(out_rrd)
    _assert_expected_entities(printed)


@pytestmark_real_bag
def test_real_processed_bag_gripper_angles_are_robotiq_knuckle_range() -> None:
    """Real gripper samples are Robotiq 2F-85 knuckle angles: within [0, 0.85] rad, and the
    episode actually moved the gripper (max > 0) -- ground truth per task-4-report.md."""
    from services.mcap_episode_reader import read_episode

    assert EPISODE_PROCESSED_MCAP is not None
    episode = read_episode(Path(EPISODE_PROCESSED_MCAP))
    if episode.gripper is None or not episode.gripper.stamps_ns:
        pytest.skip("real bag has no gripper samples")

    angles = [_knuckle_angle(v) for v in episode.gripper.values]
    assert all(0.0 <= a <= 0.85 for a in angles), f"angle out of Robotiq knuckle range: {angles}"
    assert max(angles) > 0.0, "gripper never opened/closed in this episode"
