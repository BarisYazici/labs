"""Inference target registry configuration loaded from YAML.

The inference targets live in the ``inference`` section of the data collection
config file (mounted to ``/workspace/config_data_collection.yml``), reusing the
same ``DATA_COLLECTION_CONFIG_FILE`` env override as ``DataCollectionConfig``.
If the section is absent the built-in ``fake`` local target is used.

Target ``endpoint`` values may reference environment variables (e.g.
``"${GPU_INFER_ENDPOINT}"``). They are expanded at load time and any target
whose expanded endpoint is empty or still contains an unexpanded reference is
skipped — so a tracked config can point a ``remote`` target at an optional env
var and degrade to "no remote target" on machines where it is unset.
"""

import os
from functools import lru_cache
from pathlib import Path

import yaml
from pydantic import BaseModel, Field

from models.inference import InferenceTarget


_CONFIG_FILE = Path(os.getenv("DATA_COLLECTION_CONFIG_FILE", "/workspace/config_data_collection.yml"))


def _default_targets() -> list[InferenceTarget]:
    """Return the built-in inference targets used when none are configured."""
    return [
        InferenceTarget(name="fake", endpoint="fake", type="local"),
    ]


class InferenceConfig(BaseModel):
    """Configuration for the inference target registry."""

    namespace: str = "fr3"
    default_target: str = "fake"
    targets: list[InferenceTarget] = Field(default_factory=_default_targets)

    def get_target(self, name: str) -> InferenceTarget | None:
        """Return the target with the given name, or None if not registered."""
        return next((t for t in self.targets if t.name == name), None)

    @classmethod
    def from_yaml(cls, file_path: Path = _CONFIG_FILE) -> "InferenceConfig":
        """Load InferenceConfig from the ``inference`` section of a YAML file.

        Target endpoints are env-expanded; targets whose expanded endpoint is
        empty or still contains ``$`` (an unset/unexpanded reference) are
        dropped. If the configured ``default_target`` is dropped this way, the
        first remaining target becomes the default.
        """
        with open(file_path, encoding="utf-8") as f:
            raw = yaml.safe_load(f)
        section = raw.get("inference") if isinstance(raw, dict) else None
        if not section:
            return cls()
        if isinstance(section, dict) and isinstance(section.get("targets"), list):
            targets = []
            for target in section["targets"]:
                if not isinstance(target, dict):
                    continue
                endpoint = os.path.expandvars(str(target.get("endpoint", "")))
                if not endpoint or "$" in endpoint:
                    continue  # env var unset -> target unavailable on this machine
                targets.append({**target, "endpoint": endpoint})
            section = {**section, "targets": targets}
            names = [t.get("name") for t in targets]
            if targets and section.get("default_target") not in names:
                section["default_target"] = names[0]
        return cls.model_validate(section)


@lru_cache
def load_inference_config() -> InferenceConfig:
    """Load the inference configuration. Cached to avoid repeated file reads.

    Returns:
        InferenceConfig: The target registry, falling back to the built-in
        defaults when the config file or ``inference`` section is absent.
    """
    return InferenceConfig.from_yaml() if _CONFIG_FILE.exists() else InferenceConfig()
