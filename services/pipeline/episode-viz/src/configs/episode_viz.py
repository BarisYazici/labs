"""Configuration for the episode-viz service."""

from functools import lru_cache
from pathlib import Path

from pydantic_settings import BaseSettings, SettingsConfigDict


class EpisodeVizConfig(BaseSettings):
    """Configuration for the episode-viz service, loaded from EPISODE_VIZ_-prefixed env vars."""

    model_config = SettingsConfigDict(env_prefix="EPISODE_VIZ_")

    port: int = 4100
    data_root: Path = Path("/workspace/data")
    cache_dir: Path = Path("/workspace/viz_cache")
    cache_max_bytes: int = 2 * 1024**3


@lru_cache
def load_episode_viz_config() -> EpisodeVizConfig:
    """Load configuration for the episode-viz service.

    Cached to avoid repeated validation.

    Returns:
        EpisodeVizConfig: Configuration for the episode-viz service.
    """
    return EpisodeVizConfig()
