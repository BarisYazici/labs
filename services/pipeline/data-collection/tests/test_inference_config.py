"""Tests for the inference target registry config (env expansion + skipping)."""

import textwrap
from pathlib import Path

from configs.inference import InferenceConfig

_CONFIG = textwrap.dedent(
    """
    inference:
      namespace: fr3
      default_target: fake
      targets:
        - name: remote
          endpoint: "${GPU_INFER_ENDPOINT}"
          type: remote
        - name: fake
          endpoint: fake
          type: local
    """
)


def _write(tmp_path: Path, body: str = _CONFIG) -> Path:
    path = tmp_path / "config_data_collection.yml"
    path.write_text(body, encoding="utf-8")
    return path


def test_builtin_defaults_are_fake_only() -> None:
    config = InferenceConfig()
    assert config.default_target == "fake"
    assert [t.name for t in config.targets] == ["fake"]


def test_unset_env_var_skips_target(tmp_path, monkeypatch) -> None:
    monkeypatch.delenv("GPU_INFER_ENDPOINT", raising=False)
    config = InferenceConfig.from_yaml(_write(tmp_path))
    assert [t.name for t in config.targets] == ["fake"]
    assert config.default_target == "fake"


def test_env_var_expands_into_endpoint(tmp_path, monkeypatch) -> None:
    monkeypatch.setenv("GPU_INFER_ENDPOINT", "ws://policy.example.com:8765")
    config = InferenceConfig.from_yaml(_write(tmp_path))
    remote = config.get_target("remote")
    assert remote is not None
    assert remote.endpoint == "ws://policy.example.com:8765"
    assert config.get_target("fake") is not None


def test_default_target_falls_back_when_its_target_is_skipped(tmp_path, monkeypatch) -> None:
    monkeypatch.delenv("GPU_INFER_ENDPOINT", raising=False)
    body = _CONFIG.replace("default_target: fake", "default_target: remote")
    config = InferenceConfig.from_yaml(_write(tmp_path, body))
    assert config.default_target == "fake"
    assert [t.name for t in config.targets] == ["fake"]


def test_remote_only_registry_never_substitutes_fake(tmp_path, monkeypatch) -> None:
    monkeypatch.delenv("GPU_INFER_ENDPOINT", raising=False)
    body = textwrap.dedent(
        """
        inference:
          namespace: fr3
          default_target: remote
          targets:
            - name: remote
              endpoint: "${GPU_INFER_ENDPOINT}"
              type: remote
        """
    )
    config = InferenceConfig.from_yaml(_write(tmp_path, body))
    assert config.default_target == "remote"
    assert config.targets == []
    assert config.get_target("fake") is None
