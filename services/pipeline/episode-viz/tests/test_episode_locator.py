"""Tests for episode_locator.find_episode_mcap."""

from pathlib import Path

from services.episode_locator import find_episode_mcap


def _make_episode_mcap(data_root: Path, episode_id: str, filename: str = "mcap_0.mcap") -> Path:
    """Create a fake raw_episodes/YYYY/MM/DD/<episode_id>/mcap/<filename> file under data_root."""
    mcap_dir = data_root / "raw_episodes" / "2026" / "07" / "10" / episode_id / "mcap"
    mcap_dir.mkdir(parents=True, exist_ok=True)
    mcap_path = mcap_dir / filename
    mcap_path.write_bytes(b"fake-mcap-bytes")
    return mcap_path


def test_finds_episode_mcap_in_fake_tree(tmp_path: Path) -> None:
    """Locates the .mcap file under raw_episodes/*/*/*/<episode_id>/mcap/."""
    episode_id = "019f4c5e-e888-7a98-944f-128ae0f8e630"
    expected = _make_episode_mcap(tmp_path, episode_id)

    result = find_episode_mcap(tmp_path, episode_id)

    assert result == expected


def test_returns_none_when_episode_missing(tmp_path: Path) -> None:
    """Returns None when no matching episode directory exists."""
    _make_episode_mcap(tmp_path, "some-other-episode")

    result = find_episode_mcap(tmp_path, "019f4c5e-e888-7a98-944f-128ae0f8e630")

    assert result is None


def test_ignores_other_episode_ids(tmp_path: Path) -> None:
    """Does not match a sibling episode directory whose id differs."""
    target_id = "target-episode"
    other_id = "other-episode"
    expected = _make_episode_mcap(tmp_path, target_id)
    _make_episode_mcap(tmp_path, other_id)

    result = find_episode_mcap(tmp_path, target_id)

    assert result == expected


def test_returns_first_match_when_multiple_mcap_files_present(tmp_path: Path) -> None:
    """When an episode has multiple .mcap files, returns one of them deterministically."""
    episode_id = "multi-mcap-episode"
    mcap_dir = tmp_path / "raw_episodes" / "2026" / "07" / "10" / episode_id / "mcap"
    mcap_dir.mkdir(parents=True, exist_ok=True)
    (mcap_dir / "mcap_0.mcap").write_bytes(b"first")
    (mcap_dir / "mcap_1.mcap").write_bytes(b"second")

    result = find_episode_mcap(tmp_path, episode_id)

    assert result is not None
    assert result.parent == mcap_dir
    assert result.suffix == ".mcap"


def _make_processed_episode_mcap(data_root: Path, episode_id: str, filename: str = "mcap_0.mcap") -> Path:
    """Create a fake processed_episodes/YYYY/MM/DD/<episode_id>/mcap/<filename> file under data_root."""
    mcap_dir = data_root / "processed_episodes" / "2026" / "07" / "10" / episode_id / "mcap"
    mcap_dir.mkdir(parents=True, exist_ok=True)
    mcap_path = mcap_dir / filename
    mcap_path.write_bytes(b"fake-processed-mcap-bytes")
    return mcap_path


def test_falls_back_to_processed_episodes_when_no_raw_bag_exists(tmp_path: Path) -> None:
    """Raw bags are purged after processing; locator must fall back to processed_episodes."""
    episode_id = "019f4c5e-e888-7a98-944f-128ae0f8e630"
    expected = _make_processed_episode_mcap(tmp_path, episode_id)

    result = find_episode_mcap(tmp_path, episode_id)

    assert result == expected


def test_prefers_raw_episode_over_processed_when_both_exist(tmp_path: Path) -> None:
    """Raw is the byte-for-byte source, so it must win when both trees have the episode."""
    episode_id = "019f4c5e-e888-7a98-944f-128ae0f8e630"
    expected = _make_episode_mcap(tmp_path, episode_id)
    _make_processed_episode_mcap(tmp_path, episode_id)

    result = find_episode_mcap(tmp_path, episode_id)

    assert result == expected


def test_returns_none_when_episode_missing_from_both_trees(tmp_path: Path) -> None:
    """Returns None when the episode id is absent from both raw_episodes and processed_episodes."""
    episode_id = "019f4c5e-e888-7a98-944f-128ae0f8e630"
    _make_episode_mcap(tmp_path, "some-other-episode")
    _make_processed_episode_mcap(tmp_path, "some-other-episode")

    result = find_episode_mcap(tmp_path, episode_id)

    assert result is None
