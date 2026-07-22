# Episode Viz Service

Converts recorded episode MCAPs into Rerun `.rrd` files and serves a web viewer for reviewing them.

## Overview

FastAPI service: locates a recorded episode's MCAP (raw or processed), converts it to a Rerun
`.rrd` (FK-animated FR3 URDF, gripper width, H.264 camera passthrough, `tau_ext` plots), caches the
result on disk under a size budget, and serves a browser viewer embedding the vendored
`@rerun-io/web-viewer`.

### Architecture

- **Main app** (`src/main.py`): FastAPI `app` with `/healthz`, `/rrd/{episode_id}.rrd`,
  `/viewer/{episode_id}`, and a `/viewer-assets/` static mount, run via uvicorn on `config.port`.
- **Config** (`src/configs/episode_viz.py`): `EpisodeVizConfig`, a `pydantic-settings` model loaded from
  `EPISODE_VIZ_`-prefixed environment variables.
- **Cache** (`src/services/rrd_cache.py`): `get_or_convert` converts on cache miss (per-episode
  lock so concurrent requests convert once) and prunes oldest-mtime `.rrd` files over
  `EPISODE_VIZ_CACHE_MAX_BYTES` after every conversion.

### Configuration

All settings are read from environment variables prefixed with `EPISODE_VIZ_`:

- `EPISODE_VIZ_PORT` (default `4100`): Port the service listens on.
- `EPISODE_VIZ_DATA_ROOT` (default `/workspace/data`): Root directory of recorded episode data.
- `EPISODE_VIZ_CACHE_DIR` (default `/workspace/viz_cache`): Directory used to cache converted `.rrd` files.
- `EPISODE_VIZ_CACHE_MAX_BYTES` (default `2 * 1024**3`, i.e. 2 GiB): Maximum size of the `.rrd` cache.

## Development

```bash
uv sync
uv run pytest tests/ -v
```

## Docker

```bash
docker build -f episode-viz.dockerfile -t registry.localhost/labs/episode-viz:latest .
```

Or via the standard per-service compose file (mirrors `data-processor`'s build wiring, used by the
root `task build SERVICE=episode-viz` and by `deployments/fr3_droid`'s Tiltfile/Taskfile):

```bash
docker compose build   # from this directory
```

Building the `web_viewer` stage fetches the `@rerun-io/web-viewer` npm tarball over HTTPS at build
time; on hosts where the default build network can't resolve/reach the registry, build with
`docker build --network=host ...` (or `DOCKER_BUILDKIT=1 docker compose build` with the daemon's
default bridge working) instead.

## Deployment (fr3_droid)

`deployments/fr3_droid/docker-compose.yml` runs `episode-viz` as an always-on pipeline service
(alongside `data-processor`, `data-collection`, etc.) — it is **not** gated behind the `teleop` or
`robot` profiles, so it comes up with every `docker compose up` / `tilt up` regardless of which
input/actuator profile is active:

```bash
docker compose -f deployments/fr3_droid/docker-compose.yml up -d episode-viz
```

Volumes:

- `${DATA_ROOT:-../../data}:/workspace/data:ro` — recorded episodes, mounted **read-only**.
- `${DATA_ROOT:-../../data}/viz_cache:/workspace/viz_cache` — writable `.rrd` cache, persisted on
  the host at `<DATA_ROOT>/viz_cache` (bounded by `EPISODE_VIZ_CACHE_MAX_BYTES`, default 2 GiB;
  set via the `EPISODE_VIZ_` env prefix, see Configuration above).

Port: `EPISODE_VIZ_PORT` (default `4100`), `network_mode: host`.

Usage once running:

- `GET http://<host>:4100/healthz` — liveness check.
- `GET http://<host>:4100/viewer/<episode_id>` — HTML viewer page; embeds the vendored
  `@rerun-io/web-viewer` and loads `/rrd/<episode_id>.rrd` (converting + caching it on first
  request, so the first load of a given episode takes several seconds while later loads are
  served from cache).
- `GET http://<host>:4100/rrd/<episode_id>.rrd` — the underlying Rerun recording, if you want to
  fetch/open it directly (e.g. with the `rerun` viewer/CLI).

`episode_id` is the raw episode UUID (36 lowercase hex/hyphen chars), matching the directory/file
naming under `${DATA_ROOT}`.
