"""Main entry point for the episode-viz service: FastAPI app, /healthz, rrd + viewer endpoints."""

import logging
import os
import re
from pathlib import Path

import uvicorn
from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse, HTMLResponse
from fastapi.staticfiles import StaticFiles

from configs.episode_viz import EpisodeVizConfig, load_episode_viz_config
from services.rrd_cache import EpisodeNotFoundError, get_or_convert

logger = logging.getLogger(__name__)

_SERVICE_ROOT = Path(__file__).resolve().parent.parent
_STATIC_DIR = Path(__file__).resolve().parent / "static"
_VIEWER_TEMPLATE = (_STATIC_DIR / "viewer.html").read_text()

# Default vendored web-viewer JS assets dir when $VIEWER_ASSETS_DIR is unset (local dev, after
# running scripts/fetch_viewer_assets.sh); /opt/web_viewer in docker (see the dockerfile).
_DEFAULT_VIEWER_ASSETS_DIR = _SERVICE_ROOT / "web_viewer_assets"

# PINNED to 0.34.1, matching episode-viz.dockerfile's WEB_VIEWER_VERSION build arg and
# scripts/fetch_viewer_assets.sh's WEB_VIEWER_VERSION (see those for why this must match
# rerun-sdk's version exactly). Also used as a cache-busting query param on the viewer's
# index.js entry-point import so a version bump (or a fix to this file) can't be served
# stale from a browser cache under the same URL.
WEB_VIEWER_VERSION = "0.34.1"

# Episode ids are UUIDs (36 lowercase hex/hyphen chars). Reject anything else -- including
# path-traversal attempts -- before it ever reaches a filesystem glob or cache path.
_EPISODE_ID_RE = re.compile(r"^[0-9a-f-]{36}$")


def _validate_episode_id(episode_id: str) -> None:
    if not _EPISODE_ID_RE.match(episode_id):
        raise HTTPException(status_code=422, detail=f"invalid episode_id format: {episode_id!r}")


def create_app(config: EpisodeVizConfig, viewer_assets_dir: Path) -> FastAPI:
    """Build the FastAPI app for the given config/assets dir (tests pass isolated temp dirs).

    Args:
        config: Service config (data_root, cache_dir, cache_max_bytes).
        viewer_assets_dir: Directory holding the vendored `@rerun-io/web-viewer` npm package
            files (`index.js`, `re_viewer.js`, `re_viewer_bg.wasm`, ...), served at
            `/viewer-assets/`. If it doesn't exist, the mount is skipped and `/viewer-assets/`
            404s (rather than failing app startup).

    Returns:
        The configured FastAPI app.
    """
    fastapi_app = FastAPI(
        title="Episode Viz",
        description="Converts recorded episode MCAPs to Rerun .rrd files and serves a web viewer.",
        version="0.1.0",
    )

    @fastapi_app.get("/healthz")
    def healthz() -> dict[str, str]:
        """Health check endpoint.

        Returns:
            dict[str, str]: Indicates the service is healthy.
        """
        return {"status": "ok"}

    @fastapi_app.get("/rrd/{episode_id}.rrd")
    async def get_rrd(episode_id: str) -> FileResponse:
        """Serve the (converting-if-needed, cached) .rrd for `episode_id`.

        Returns:
            FileResponse: The .rrd bytes, `application/octet-stream`.
        """
        _validate_episode_id(episode_id)
        try:
            rrd_path = await get_or_convert(episode_id, config)
        except EpisodeNotFoundError:
            raise HTTPException(status_code=404, detail=f"episode {episode_id!r} not found") from None
        except Exception as exc:  # noqa: BLE001 - conversion failures are surfaced to the client, not swallowed
            logger.exception("conversion failed for episode %s", episode_id)
            raise HTTPException(status_code=500, detail=f"conversion failed: {exc}") from exc
        return FileResponse(rrd_path, media_type="application/octet-stream")

    @fastapi_app.get("/viewer/{episode_id}", response_class=HTMLResponse)
    def get_viewer(episode_id: str) -> HTMLResponse:
        """Serve the viewer page, templated with this episode's `/rrd/{id}.rrd` URL.

        Returns:
            HTMLResponse: The viewer page.
        """
        _validate_episode_id(episode_id)
        html = _VIEWER_TEMPLATE.replace("{{RRD_URL}}", f"/rrd/{episode_id}.rrd")
        html = html.replace("{{WEB_VIEWER_VERSION}}", WEB_VIEWER_VERSION)
        return HTMLResponse(html)

    if viewer_assets_dir.is_dir():
        fastapi_app.mount("/viewer-assets", StaticFiles(directory=viewer_assets_dir), name="viewer-assets")
    else:
        logger.warning("viewer assets dir %s does not exist; /viewer-assets/ will 404", viewer_assets_dir)

    return fastapi_app


app: FastAPI = create_app(
    load_episode_viz_config(),
    Path(os.environ.get("VIEWER_ASSETS_DIR", _DEFAULT_VIEWER_ASSETS_DIR)),
)


if __name__ == "__main__":
    config: EpisodeVizConfig = load_episode_viz_config()
    uvicorn.run("main:app", host="0.0.0.0", port=config.port)  # noqa: S104
