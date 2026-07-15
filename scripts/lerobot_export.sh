#!/usr/bin/env bash
# One-command export: raw teleop MCAP episodes -> a single LeRobot dataset.
#
#   raw_episodes/**  --(H.264, temp)-->  --(sync + LeRobot)-->  datasets/lerobot/<name>
#
# The H.264 intermediate lives in a temp dir that is deleted on exit, so the user
# only ever sees two layers: raw_episodes/ in, datasets/lerobot/ out. Temporal
# camera/robot/action synchronisation (dataset-builder's TemporalSynchronizer +
# sub-ms clock-sync guard, on header.stamp) runs inside stage 2 — it is part of
# this pipeline, not an extra step.
#
# Usage:
#   scripts/lerobot_export.sh DATASET=my_dataset [INPUT=data/raw_episodes]
#       [DEPLOYMENT=deployments/fr3_station] [FPS=20] [LIMIT=0] [OUTPUT=...]
set -euo pipefail

# --- args (KEY=VALUE, order-independent) -------------------------------------
for kv in "$@"; do case "$kv" in *=*) export "${kv?}";; esac; done
: "${DATASET:?Usage: scripts/lerobot_export.sh DATASET=<name> [INPUT=..] [DEPLOYMENT=..] [FPS=20] [LIMIT=0]}"

REPO="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
INPUT="${INPUT:-$REPO/data/raw_episodes}"
DEPLOYMENT="${DEPLOYMENT:-$REPO/deployments/fr3_station}"
OUTPUT="${OUTPUT:-$REPO/data/datasets/lerobot/$DATASET}"
FPS="${FPS:-20}"
LIMIT="${LIMIT:-0}"
IMAGE="${IMAGE:-registry.localhost/labs/dataset-builder:latest}"
DP="$REPO/services/pipeline/data-processor"
DB_SRC="$REPO/services/pipeline/dataset-builder/src"

# Make paths absolute (INPUT/OUTPUT may be given relative to the repo root).
case "$INPUT" in /*) ;; *) INPUT="$REPO/$INPUT";; esac
case "$OUTPUT" in /*) ;; *) OUTPUT="$REPO/$OUTPUT";; esac
case "$DEPLOYMENT" in /*) ;; *) DEPLOYMENT="$REPO/$DEPLOYMENT";; esac

TMP="$(mktemp -d "${TMPDIR:-/tmp}/lerobot_export.XXXXXX")"
cleanup() { rm -rf "$TMP"; }
trap cleanup EXIT

echo "==> LeRobot export: $DATASET"
echo "    input      : $INPUT"
echo "    output     : $OUTPUT"
echo "    deployment : $(basename "$DEPLOYMENT")   fps=$FPS   limit=${LIMIT:-0}"
echo "    (temp intermediate: $TMP — auto-deleted)"

# --- stage 1: raw Image MCAP -> H.264 CompressedVideo MCAP (parallel, temp) ---
echo "==> [1/2] compressing camera streams (raw -> H.264)"
( cd "$DP" && PYTHONPATH=src uv run --quiet python src/scripts/batch_convert.py \
    --input-dir "$INPUT" --output-dir "$TMP" \
    $([ "${LIMIT:-0}" != "0" ] && echo "--limit $LIMIT") )

# --- stage 2: CompressedVideo MCAP -> synchronised LeRobot dataset ------------
echo "==> [2/2] synchronising + building LeRobot dataset"
LOG="$TMP/_build.log"
docker run --rm --user root \
  -v "$REPO/data:/workspace/data" \
  -v "$DB_SRC:/workspace/src" \
  -v "$REPO/deployments:/workspace/deployments" \
  -v "$TMP:/workspace/_processed" \
  "$IMAGE" ./entrypoint.sh \
    --dataset-name "$DATASET" \
    --deployment-dir "/workspace/deployments/$(basename "$DEPLOYMENT")" \
    --output "/workspace/data/datasets/lerobot/$DATASET" \
    --fps "$FPS" \
    batch --input-dir /workspace/_processed 2>&1 | tee "$LOG"

# hand ownership of the dataset back to the invoking user (container runs as root)
docker run --rm --user root -v "$REPO/data:/workspace/data" "$IMAGE" \
  bash -lc "chown -R $(id -u):$(id -g) /workspace/data/datasets/lerobot/$DATASET" >/dev/null 2>&1 || true

# --- report: episodes, data-loss, sync health --------------------------------
echo "==> summary"
built="$(grep -oE 'Batch build completed: [0-9]+ episodes' "$LOG" | grep -oE '[0-9]+' | tail -1 || true)"
skipped_eps="$(grep -c 'Skipping episode' "$LOG" || true)"
skipped_msgs="$(grep -oE 'Skipped [0-9]+ undecodable' "$LOG" | grep -oE '[0-9]+' | paste -sd+ - | bc 2>/dev/null || echo 0)"
clock_ok="$(grep -c 'Clock-sync verification passed' "$LOG" || true)"
echo "    episodes built     : ${built:-0}"
echo "    episodes skipped   : ${skipped_eps:-0}   (see log if >0)"
echo "    corrupt records dropped: ${skipped_msgs:-0}"
echo "    clock-sync passed  : ${clock_ok:-0} episodes (camera/robot/action share a clock, sub-ms)"
if [ -f "$OUTPUT/meta/info.json" ]; then
  echo "    dataset            : $OUTPUT"
  du -sh "$OUTPUT" 2>/dev/null | awk '{print "    size               : "$1}'
fi
echo "==> done."
