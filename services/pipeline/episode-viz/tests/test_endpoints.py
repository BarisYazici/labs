"""Tests for the /rrd, /viewer, and /viewer-assets HTTP endpoints.

`convert_episode` is monkeypatched to write a small marker file -- no real MCAP conversion runs
here (see `test_rrd_converter.py` for that); these tests exercise routing, status codes, caching
behavior, and static asset serving only.
"""

import subprocess
from collections.abc import Iterator
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from configs.episode_viz import EpisodeVizConfig
from main import create_app
from services import rrd_cache

KNOWN_EPISODE_ID = "12345678-1234-1234-1234-123456789012"
UNKNOWN_EPISODE_ID = "00000000-0000-0000-0000-000000000000"
FAKE_RRD_BYTES = b"fake-rrd-bytes"

_REWRITE_SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "rewrite_viewer_import.sh"


def _seed_episode(data_root: Path, episode_id: str) -> None:
    mcap_dir = data_root / "processed_episodes" / "2026" / "07" / "10" / episode_id / "mcap"
    mcap_dir.mkdir(parents=True)
    (mcap_dir / "episode.mcap").touch()


@pytest.fixture
def convert_calls(monkeypatch: pytest.MonkeyPatch) -> list[Path]:
    """Monkeypatch convert_episode to write a marker file instead of really converting."""
    calls: list[Path] = []

    def fake_convert(mcap_path: Path, urdf_assets_dir: Path, out_rrd: Path) -> None:
        calls.append(mcap_path)
        out_rrd.write_bytes(FAKE_RRD_BYTES)

    monkeypatch.setattr(rrd_cache, "convert_episode", fake_convert)
    return calls


@pytest.fixture
def viewer_assets_dir(tmp_path: Path) -> Path:
    """A vendored-viewer-assets stand-in: an index.js and a real-extension .wasm file."""
    assets = tmp_path / "viewer_assets"
    assets.mkdir()
    (assets / "index.js").write_text("export class WebViewer {}\n")
    (assets / "re_viewer_bg.wasm").write_bytes(b"\x00asm\x01\x00\x00\x00")
    return assets


@pytest.fixture
def client(
    tmp_path: Path, convert_calls: list[Path], viewer_assets_dir: Path
) -> Iterator[TestClient]:
    data_root = tmp_path / "data"
    _seed_episode(data_root, KNOWN_EPISODE_ID)

    config = EpisodeVizConfig(
        data_root=data_root,
        cache_dir=tmp_path / "cache",
        cache_max_bytes=2 * 1024**3,
    )
    app = create_app(config, viewer_assets_dir)
    with TestClient(app) as test_client:
        yield test_client


# ---------------------------------------------------------------------------
# GET /rrd/{episode_id}.rrd
# ---------------------------------------------------------------------------


def test_rrd_endpoint_serves_bytes_for_known_episode(client: TestClient) -> None:
    response = client.get(f"/rrd/{KNOWN_EPISODE_ID}.rrd")

    assert response.status_code == 200
    assert response.content == FAKE_RRD_BYTES
    assert response.headers["content-type"] == "application/octet-stream"


def test_rrd_endpoint_second_request_is_served_from_cache(
    client: TestClient, convert_calls: list[Path]
) -> None:
    first = client.get(f"/rrd/{KNOWN_EPISODE_ID}.rrd")
    second = client.get(f"/rrd/{KNOWN_EPISODE_ID}.rrd")

    assert first.status_code == second.status_code == 200
    assert len(convert_calls) == 1, "second request must not re-convert"


def test_rrd_endpoint_404_for_unknown_episode(client: TestClient) -> None:
    response = client.get(f"/rrd/{UNKNOWN_EPISODE_ID}.rrd")

    assert response.status_code == 404
    assert UNKNOWN_EPISODE_ID in response.json()["detail"]


@pytest.mark.parametrize(
    "bad_id",
    [
        "short",
        "ABCDEFGH-1234-1234-1234-123456789012",  # uppercase not allowed
        "gggggggg-gggg-gggg-gggg-gggggggggggg",  # right length, non-hex charset
    ],
)
def test_rrd_endpoint_422_for_malformed_episode_id(client: TestClient, bad_id: str) -> None:
    response = client.get(f"/rrd/{bad_id}.rrd")

    assert response.status_code == 422


def test_rrd_endpoint_path_traversal_attempt_never_reaches_the_filesystem(client: TestClient) -> None:
    """A literal '../' segment is normalized away by the HTTP client/router before routing, so
    this never reaches our handler with slashes intact -- it either 404s at the router (this
    assertion) or, if a client sent the raw un-normalized bytes, would 422 on `_validate_episode_id`
    since '/' and '.' fall outside `^[0-9a-f-]{36}$` -- there is no path through which it is
    treated as a valid episode id either way.
    """
    response = client.get("/rrd/../../../../etc/passwd.rrd")

    assert response.status_code in (404, 422)


def test_rrd_endpoint_500_on_converter_failure(
    client: TestClient, monkeypatch: pytest.MonkeyPatch
) -> None:
    def raising_convert(mcap_path: Path, urdf_assets_dir: Path, out_rrd: Path) -> None:
        raise RuntimeError("conversion blew up")

    monkeypatch.setattr(rrd_cache, "convert_episode", raising_convert)

    response = client.get(f"/rrd/{KNOWN_EPISODE_ID}.rrd")

    assert response.status_code == 500
    assert "conversion blew up" in response.json()["detail"]


# ---------------------------------------------------------------------------
# GET /viewer/{episode_id}
# ---------------------------------------------------------------------------


def test_viewer_endpoint_returns_html_with_rrd_url(client: TestClient) -> None:
    response = client.get(f"/viewer/{KNOWN_EPISODE_ID}")

    assert response.status_code == 200
    assert "text/html" in response.headers["content-type"]
    assert f"/rrd/{KNOWN_EPISODE_ID}.rrd" in response.text
    assert 'new URL("/rrd/' in response.text  # resolved to an absolute, same-origin URL
    assert "Preparing replay" in response.text
    assert "/viewer-assets/index.js?v=0.34.1" in response.text


def test_viewer_endpoint_422_for_malformed_episode_id(client: TestClient) -> None:
    response = client.get("/viewer/not-a-uuid")

    assert response.status_code == 422


# ---------------------------------------------------------------------------
# Static mount: /viewer-assets/
# ---------------------------------------------------------------------------


def test_viewer_assets_serves_index_js(client: TestClient) -> None:
    response = client.get("/viewer-assets/index.js")

    assert response.status_code == 200
    assert "WebViewer" in response.text


def test_viewer_assets_serves_wasm_with_correct_content_type(client: TestClient) -> None:
    response = client.get("/viewer-assets/re_viewer_bg.wasm")

    assert response.status_code == 200
    assert response.headers["content-type"] == "application/wasm"


def test_viewer_assets_mount_missing_dir_404s_instead_of_failing_startup(tmp_path: Path) -> None:
    """A missing viewer_assets_dir must not prevent the app from starting."""
    config = EpisodeVizConfig(
        data_root=tmp_path / "data",
        cache_dir=tmp_path / "cache",
        cache_max_bytes=2 * 1024**3,
    )
    app = create_app(config, tmp_path / "does-not-exist")

    with TestClient(app) as test_client:
        response = test_client.get("/viewer-assets/index.js")

    assert response.status_code == 404


# ---------------------------------------------------------------------------
# scripts/rewrite_viewer_import.sh -- extensionless re_viewer import rewrite
# ---------------------------------------------------------------------------
#
# Regression test for the browser bug: @rerun-io/web-viewer's `index.js` ships
# `import("./re_viewer")`, an extensionless ESM specifier that only bundlers resolve. Served as
# plain ESM (no bundler in the loop, see episode-viz.dockerfile's web_viewer stage), the browser
# requests the literal extensionless path and 404s:
# `TypeError: Failed to fetch dynamically imported module: .../viewer-assets/re_viewer`.
# scripts/fetch_viewer_assets.sh and the dockerfile both call rewrite_viewer_import.sh at
# vendoring time to fix this; these tests run the actual script against mini fixture files
# (no npm/network needed) so a regression in the rewrite logic itself is caught fast.


def test_rewrite_viewer_import_rewrites_extensionless_specifier(tmp_path: Path) -> None:
    index_js = tmp_path / "index.js"
    index_js.write_text('  return (await import("./re_viewer")).default;\n')

    result = subprocess.run(
        ["bash", str(_REWRITE_SCRIPT), str(index_js)],
        capture_output=True,
        text=True,
        timeout=10,
    )

    assert result.returncode == 0, result.stderr
    rewritten = index_js.read_text()
    assert "./re_viewer.js" in rewritten
    assert 'import("./re_viewer")' not in rewritten


def test_rewrite_viewer_import_fails_loudly_when_pattern_missing(tmp_path: Path) -> None:
    """A future web-viewer version bump that drops/changes the extensionless import must fail
    the build loudly instead of silently shipping a broken viewer."""
    original = '  return (await import("./re_viewer.js")).default;\n'
    index_js = tmp_path / "index.js"
    index_js.write_text(original)

    result = subprocess.run(
        ["bash", str(_REWRITE_SCRIPT), str(index_js)],
        capture_output=True,
        text=True,
        timeout=10,
    )

    assert result.returncode != 0
    assert "not found" in result.stderr.lower()
    assert index_js.read_text() == original, "file must be left untouched on failure"
