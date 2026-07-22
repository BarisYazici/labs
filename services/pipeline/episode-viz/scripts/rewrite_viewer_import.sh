#!/usr/bin/env bash
###############################################################################
# rewrite_viewer_import.sh INDEX_JS_PATH
#
# Rewrite the vendored `@rerun-io/web-viewer` package's `index.js` extensionless
# dynamic import -- `import("./re_viewer")` -- to `import("./re_viewer.js")`.
#
# Why: bundlers resolve extensionless ESM specifiers automatically (trying
# `.js`, `.mjs`, etc.), but episode-viz serves the vendored assets directory
# as plain static files at `/viewer-assets/` with no bundler in the loop.
# A real browser therefore requests the literal path
# `/viewer-assets/re_viewer` (no extension) for the dynamic import and gets a
# 404: `TypeError: Failed to fetch dynamically imported module:
# .../viewer-assets/re_viewer`. Rewriting the specifier at vendoring time
# fixes this without touching the (much larger, wasm-loading) `re_viewer.js`
# itself, which has no other extensionless imports.
#
# Called identically by both places that produce a web-viewer assets
# directory, so they stay in sync:
#   - scripts/fetch_viewer_assets.sh (local dev, via `npm pack`)
#   - episode-viz.dockerfile's `web_viewer` build stage (via direct tarball curl)
#
# Fails loudly (non-zero exit) if the expected extensionless import is not
# found, so a future @rerun-io/web-viewer version bump surfaces this
# assumption instead of silently shipping a broken viewer.
###############################################################################
set -euo pipefail

if [[ $# -ne 1 ]]; then
    echo "usage: $0 INDEX_JS_PATH" >&2
    exit 2
fi

INDEX_JS="$1"

if [[ ! -f "${INDEX_JS}" ]]; then
    echo "[rewrite_viewer_import] not found: ${INDEX_JS}" >&2
    exit 3
fi

if ! grep -qF 'import("./re_viewer")' "${INDEX_JS}"; then
    echo "[rewrite_viewer_import] expected extensionless import(\"./re_viewer\") not found in ${INDEX_JS} -- web-viewer package layout may have changed, update this script" >&2
    exit 4
fi

sed -i 's#import("\./re_viewer")#import("./re_viewer.js")#' "${INDEX_JS}"
echo "[rewrite_viewer_import] rewrote extensionless re_viewer import -> re_viewer.js in ${INDEX_JS}"
