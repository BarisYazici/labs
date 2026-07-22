"""Locate a recorded episode's MCAP file on disk given its episode id."""

from pathlib import Path


# Raw bags are purged from the station once processed (see data-processor's
# `delete_raw_episode`), so `raw_episodes` is only ever populated for a short window after
# recording. Try it first (it's the byte-for-byte source), then fall back to
# `processed_episodes` -- the durable copy that survives raw deletion.
_SEARCH_BASES: tuple[str, ...] = ("raw_episodes", "processed_episodes")


def find_episode_mcap(data_root: Path, episode_id: str) -> Path | None:
    """Find an episode's MCAP file, preferring the raw bag over the processed one.

    Globs `raw_episodes/*/*/*/{episode_id}/mcap/*.mcap` under `data_root` first (the three
    wildcards match the year/month/day directories written by the recorder); if no raw bag
    is found (it has been purged after processing), falls back to
    `processed_episodes/*/*/*/{episode_id}/mcap/*.mcap`.

    Args:
        data_root: Root data directory containing `raw_episodes/` and/or `processed_episodes/`.
        episode_id: Episode UUID to locate.

    Returns:
        Path to the first matching .mcap file, or None if no episode matches in either tree.
    """
    for base in _SEARCH_BASES:
        pattern = f"{base}/*/*/*/{episode_id}/mcap/*.mcap"
        matches = sorted(data_root.glob(pattern))
        if matches:
            return matches[0]
    return None
