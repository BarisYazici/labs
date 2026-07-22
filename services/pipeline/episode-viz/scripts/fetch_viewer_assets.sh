#!/usr/bin/env bash
###############################################################################
# fetch_viewer_assets.sh OUTPUT_DIR
#
# Fetch the vendored `@rerun-io/web-viewer` npm package into OUTPUT_DIR so
# episode-viz can serve it at `/viewer-assets/` without a runtime npm/CDN
# dependency. OUTPUT_DIR is gitignored (see .gitignore -> web_viewer_assets/)
# and is never committed.
#
# PINNED to 0.34.1 -- must match this service's rerun-sdk version exactly
# (RRDs are only forward/backward compatible across a narrow version window;
# see the package's own README). Bump both together, never independently.
#
# What it produces in OUTPUT_DIR (the package's own `files` list in
# package.json, verified by extracting the real tarball):
#   index.js / index.d.ts / index.js.map / index.d.ts.map / index.ts
#   re_viewer.js / re_viewer.d.ts
#   re_viewer_bg.wasm / re_viewer_bg.wasm.d.ts   (~48 MB; the actual viewer)
#   package.json / tsconfig.json / README.md
#
# `index.js` resolves `re_viewer_bg.wasm` via `new URL("./re_viewer_bg.wasm",
# import.meta.url)` when served as-is (no `base_url` option needed), so
# serving OUTPUT_DIR directly as a static directory at any mount point works.
#
# Idempotent: OUTPUT_DIR is recreated from scratch on every run. `npm pack`
# downloads straight to a temp dir that is always cleaned up.
#
# Requires: npm (or curl, see the direct-tarball fallback comment below).
###############################################################################
set -euo pipefail

WEB_VIEWER_VERSION="0.34.1"
WEB_VIEWER_PKG="@rerun-io/web-viewer@${WEB_VIEWER_VERSION}"

if [[ $# -ne 1 ]]; then
    echo "usage: $0 OUTPUT_DIR" >&2
    exit 2
fi

OUTPUT_DIR="$(mkdir -p "$1" && cd "$1" && pwd)"   # absolutize
WORK_DIR="$(mktemp -d)"

cleanup() { rm -rf "${WORK_DIR}"; }
trap cleanup EXIT

echo "[fetch_viewer_assets] output dir : ${OUTPUT_DIR}"
echo "[fetch_viewer_assets] package    : ${WEB_VIEWER_PKG}"

# --- 1. fetch the package tarball -------------------------------------------
# `npm pack` writes a .tgz of exactly what would be published/installed (same
# `files` list npm install would extract) without touching any project
# package.json/node_modules. The dockerfile stage uses the equivalent direct
# tarball download instead (`curl .../web-viewer-0.34.1.tgz`), so both paths
# fetch byte-identical content from the npm registry.
( cd "${WORK_DIR}" && npm pack "${WEB_VIEWER_PKG}" --silent >/dev/null )
TARBALL="$(find "${WORK_DIR}" -maxdepth 1 -name '*.tgz' | head -n1)"
if [[ -z "${TARBALL}" ]]; then
    echo "[fetch_viewer_assets] npm pack produced no tarball" >&2
    exit 1
fi
echo "[fetch_viewer_assets] fetched $(basename "${TARBALL}")"

# --- 2. recreate OUTPUT_DIR, extract the package's files/ -------------------
# Guard the destructive wipe: OUTPUT_DIR is already absolutized above, but refuse
# to ever `rm -rf` a root/empty/too-shallow or obviously-system path.
case "${OUTPUT_DIR}" in
    "" | "/")
        echo "[fetch_viewer_assets] refusing to wipe empty or root path: '${OUTPUT_DIR}'" >&2
        exit 3
        ;;
    /bin | /boot | /dev | /etc | /home | /lib | /lib64 | /opt | /proc | /root | /run | /sbin | /srv | /sys | /tmp | /usr | /var)
        echo "[fetch_viewer_assets] refusing to wipe system dir: '${OUTPUT_DIR}'" >&2
        exit 3
        ;;
esac
depth="$(echo "${OUTPUT_DIR}" | tr -cd '/' | wc -c)"
if [[ "${depth}" -lt 2 ]]; then
    echo "[fetch_viewer_assets] refusing to wipe suspiciously shallow path: '${OUTPUT_DIR}'" >&2
    exit 3
fi
rm -rf "${OUTPUT_DIR:?}"/*
mkdir -p "${OUTPUT_DIR}"

tar xzf "${TARBALL}" -C "${WORK_DIR}"
cp -a "${WORK_DIR}/package/." "${OUTPUT_DIR}/"

# --- 3. rewrite the extensionless `re_viewer` dynamic import -----------------
# See rewrite_viewer_import.sh for why (plain-ESM serving, no bundler); the
# dockerfile's web_viewer build stage applies the identical rewrite so both
# paths that produce a web-viewer assets directory stay in sync.
"$(dirname "${BASH_SOURCE[0]}")/rewrite_viewer_import.sh" "${OUTPUT_DIR}/index.js"

echo "[fetch_viewer_assets] done -> ${OUTPUT_DIR}/index.js (+ re_viewer_bg.wasm)"
