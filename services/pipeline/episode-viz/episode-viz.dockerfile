####################################################################################################
# episode-viz: plain Python + uv service, no ROS dependency.
####################################################################################################
ARG UV_VERSION=0.8.22
FROM ghcr.io/astral-sh/uv:${UV_VERSION} AS uv
FROM python:3.12-slim AS deps

COPY --from=uv /uv /usr/local/bin/uv

# Both /workspace (for `python -m src.main`) and /workspace/src (for `from configs...` imports).
ENV PYTHONPATH="/workspace:/workspace/src"
ENV PYTHONUNBUFFERED=1

WORKDIR /workspace

####################################################################################################
# Stage: assets -- fetch the FR3 URDF + visual meshes at build time.
# The meshes are deliberately absent from git history; this stage clones the
# pinned franka_description tag, renders fr3.urdf via standalone xacro (no ROS),
# and keeps only visual meshes under /opt/fr3_assets. Both runtime stages copy
# the result in and point FR3_ASSETS_DIR at it.
#
# `curl` is installed here (not just git/ca-certificates) because the `web_viewer` stage below
# builds FROM this stage and needs it to fetch the npm tarball.
FROM deps AS assets

RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends git ca-certificates curl \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/*

COPY scripts/fetch_urdf_assets.sh /usr/local/bin/fetch_urdf_assets.sh
RUN bash /usr/local/bin/fetch_urdf_assets.sh /opt/fr3_assets

####################################################################################################
# Stage: web_viewer -- vendor the @rerun-io/web-viewer npm package's dist files at build time.
#
# PINNED to 0.34.1, matching this image's rerun-sdk version exactly (see pyproject.toml);
# bump both together, never independently -- RRDs are only compatible across a narrow version
# window (see the package's own README). Fetched directly from the npm registry tarball (no
# node/npm needed in the image, and no project package.json/node_modules churn) -- this is the
# same tarball `scripts/fetch_viewer_assets.sh` extracts for local dev, just via curl instead of
# `npm pack`. `curl`/`ca-certificates` are already installed by the `assets` stage above.
FROM assets AS web_viewer

COPY scripts/rewrite_viewer_import.sh /usr/local/bin/rewrite_viewer_import.sh

ARG WEB_VIEWER_VERSION=0.34.1
# `index.js` ships an extensionless dynamic import (`import("./re_viewer")`) that bundlers
# resolve automatically but that a plain HTTP server cannot -- this image serves /opt/web_viewer
# as-is with no bundler in the loop, so the browser 404s on the literal path
# `/viewer-assets/re_viewer`. rewrite_viewer_import.sh rewrites it to `./re_viewer.js` at
# vendoring time (see that script for the full explanation) and fails loudly if the expected
# pattern is missing, so a future web-viewer version bump surfaces the assumption instead of
# silently shipping a broken viewer. scripts/fetch_viewer_assets.sh applies the identical
# rewrite for local dev, so both paths that produce a web-viewer assets directory stay in sync.
RUN mkdir -p /opt/web_viewer \
    && curl -fsSL "https://registry.npmjs.org/@rerun-io/web-viewer/-/web-viewer-${WEB_VIEWER_VERSION}.tgz" \
    | tar xz -C /opt/web_viewer --strip-components=1 \
    && /usr/local/bin/rewrite_viewer_import.sh /opt/web_viewer/index.js

####################################################################################################
# Stage: dev
FROM deps AS dev

RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends curl iputils-ping vim-tiny wget \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace

COPY pyproject.toml pyproject.toml
COPY uv.lock uv.lock

RUN --mount=type=cache,target=/root/.cache/uv \
    --mount=type=bind,source=uv.lock,target=uv.lock \
    --mount=type=bind,source=pyproject.toml,target=pyproject.toml \
    uv sync --frozen

COPY src src
COPY entrypoint.sh entrypoint.sh

# FR3 URDF + visual meshes fetched at build time (Task 3).
COPY --from=assets /opt/fr3_assets /opt/fr3_assets
ENV FR3_ASSETS_DIR=/opt/fr3_assets

# Vendored @rerun-io/web-viewer JS/wasm assets fetched at build time (Task 5).
COPY --from=web_viewer /opt/web_viewer /opt/web_viewer
ENV VIEWER_ASSETS_DIR=/opt/web_viewer

ARG BUILD_CREATED
ARG BUILD_TARGET
ARG BUILD_VERSION
ARG GIT_COMMIT
LABEL \
    de.franka.image.build-target=$BUILD_TARGET \
    de.franka.image.created=$BUILD_CREATED \
    de.franka.image.git-commit=$GIT_COMMIT \
    de.franka.image.title="Episode Viz" \
    de.franka.image.version=$BUILD_VERSION \
    de.franka.service.name="episode-viz"
ENV BUILD_CREATED=$BUILD_CREATED
ENV BUILD_TARGET=$BUILD_TARGET
ENV BUILD_VERSION=$BUILD_VERSION
ENV GIT_COMMIT=$GIT_COMMIT

CMD ["./entrypoint.sh"]

####################################################################################################
# Stage: prod
FROM deps AS prod

RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends curl iputils-ping vim-tiny wget \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
ENV UV_COMPILE_BYTECODE=1

COPY uv.lock uv.lock
COPY pyproject.toml pyproject.toml

RUN --mount=type=cache,target=/root/.cache/uv \
    --mount=type=bind,source=uv.lock,target=uv.lock \
    --mount=type=bind,source=pyproject.toml,target=pyproject.toml \
    uv sync --frozen --no-install-project --no-dev

COPY src src

RUN --mount=type=cache,target=/root/.cache/uv \
    uv sync --frozen --no-dev

COPY entrypoint.sh entrypoint.sh

# FR3 URDF + visual meshes fetched at build time (Task 3).
COPY --from=assets /opt/fr3_assets /opt/fr3_assets
ENV FR3_ASSETS_DIR=/opt/fr3_assets

# Vendored @rerun-io/web-viewer JS/wasm assets fetched at build time (Task 5).
COPY --from=web_viewer /opt/web_viewer /opt/web_viewer
ENV VIEWER_ASSETS_DIR=/opt/web_viewer

ARG BUILD_CREATED
ARG BUILD_TARGET
ARG BUILD_VERSION
ARG GIT_COMMIT
LABEL \
    de.franka.image.build-target=$BUILD_TARGET \
    de.franka.image.created=$BUILD_CREATED \
    de.franka.image.git-commit=$GIT_COMMIT \
    de.franka.image.title="Episode Viz" \
    de.franka.image.version=$BUILD_VERSION \
    de.franka.service.name="episode-viz"
ENV BUILD_CREATED=$BUILD_CREATED
ENV BUILD_TARGET=$BUILD_TARGET
ENV BUILD_VERSION=$BUILD_VERSION
ENV GIT_COMMIT=$GIT_COMMIT

CMD ["./entrypoint.sh"]
