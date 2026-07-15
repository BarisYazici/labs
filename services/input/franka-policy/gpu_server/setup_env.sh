#!/usr/bin/env bash
# ─────────────────────────────────────────────────────────────────────────────
# setup_env.sh — bootstrap the franka-policy GPU inference venv on the GPU
#                workstation (tested on an RTX 6000 Ada; python3.12).
#
# Idempotent. Re-running is safe — it converges to the same state.
# ALL writes are confined to $INSTALL_ROOT (default: $HOME). It NEVER mutates the
# shared venv ($SHARED_SP, if you layer one) — that is read-only and shared.
#
# Two modes:
#   --reuse-shared  (DEFAULT) LAYERED venv. Build a dedicated venv, then layer the
#                   PROVEN shared site-packages onto it via a .pth file (read-only,
#                   no mutation) and pip-install only the one missing dep
#                   (websockets). Fast (~seconds) + isolated + proven.
#   --standalone    Fully self-contained venv: pip install the pinned cu128 torch
#                   + requirements.txt. Use ONLY when the shared venv is gone.
#                   Slow (downloads torch/lerobot) but needs no shared env.
#
# At the end it verifies torch.cuda is available and runs the server --self-check.
#
# Usage:
#   ./setup_env.sh                 # layered (default)
#   ./setup_env.sh --reuse-shared
#   ./setup_env.sh --standalone
# ─────────────────────────────────────────────────────────────────────────────
set -euo pipefail

# ---- knobs (override via env) ----
INSTALL_ROOT="${INSTALL_ROOT:-$HOME}"
VENV="${VENV:-$INSTALL_ROOT/venvs/franka_policy}"
SHARED_SP="${SHARED_SP:-/opt/venvs/lerobot/lib/python3.12/site-packages}"
PYTHON_BIN="${PYTHON_BIN:-python3.12}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REQ="$SCRIPT_DIR/requirements.txt"
CU_INDEX="https://download.pytorch.org/whl/cu128"

MODE="reuse-shared"
for arg in "$@"; do
  case "$arg" in
    --reuse-shared) MODE="reuse-shared" ;;
    --standalone)   MODE="standalone" ;;
    -h|--help) grep '^#' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown arg: $arg (use --reuse-shared | --standalone)" >&2; exit 2 ;;
  esac
done

echo "==> franka-policy GPU env bootstrap"
echo "    mode      : $MODE"
echo "    venv      : $VENV"
echo "    install root: $INSTALL_ROOT"
echo "    python    : $PYTHON_BIN"

# ---- guardrail: never write outside $INSTALL_ROOT ----
case "$VENV" in
  "$INSTALL_ROOT"/*) : ;;
  *) echo "REFUSING: \$VENV ($VENV) is outside \$INSTALL_ROOT ($INSTALL_ROOT)"; exit 1 ;;
esac

# ---- 1. dedicated venv ----
if [ ! -x "$VENV/bin/python" ]; then
  echo "==> [1/4] creating venv at $VENV"
  mkdir -p "$(dirname "$VENV")"
  "$PYTHON_BIN" -m venv "$VENV"
else
  echo "==> [1/4] venv already exists at $VENV (reusing)"
fi
PY="$VENV/bin/python"
"$PY" -m pip install --quiet --upgrade pip >/dev/null

# ---- 2. dependencies ----
NEW_SP="$("$PY" -c 'import site; print(site.getsitepackages()[0])')"

if [ "$MODE" = "reuse-shared" ]; then
  echo "==> [2/4] LAYERING shared env (read-only) onto $NEW_SP"
  if [ ! -d "$SHARED_SP" ]; then
    echo "ERROR: shared site-packages not found: $SHARED_SP"
    echo "       The shared lerobot venv is unavailable — rerun with --standalone."
    exit 1
  fi
  # Write the shared site-packages path into a .pth so the dedicated venv's
  # interpreter ALSO searches it. zz_ prefix => loaded last (our venv wins on
  # name clashes). This does NOT modify the shared env in any way.
  echo "$SHARED_SP" > "$NEW_SP/zz_shared_lerobot.pth"
  echo "    wrote $NEW_SP/zz_shared_lerobot.pth -> $SHARED_SP"
  echo "==> installing the only missing dep (websockets) into the dedicated venv"
  "$PY" -m pip install --quiet websockets
else
  echo "==> [2/4] STANDALONE install (cu128 torch + requirements.txt)"
  echo "    installing torch==2.10.0 from $CU_INDEX (large download)"
  "$PY" -m pip install --index-url "$CU_INDEX" torch==2.10.0
  echo "    installing the rest from $REQ"
  "$PY" -m pip install -r "$REQ"
fi

# ---- 3. verify torch + CUDA ----
echo "==> [3/4] verifying torch + CUDA"
"$PY" - <<'PY'
import torch
print("    torch        :", torch.__version__)
ok = torch.cuda.is_available()
print("    cuda.is_available:", ok)
if ok:
    print("    device       :", torch.cuda.get_device_name(0))
import numpy, cv2, msgpack, websockets, lerobot
print("    numpy        :", numpy.__version__)
print("    opencv       :", cv2.__version__)
print("    msgpack      :", msgpack.__version__)
print("    lerobot      :", getattr(lerobot, "__version__", "?"))
import sys
sys.exit(0 if ok else 3)
PY

# ---- 4. server self-check (wire/codec round-trip; no model load) ----
echo "==> [4/4] server --self-check"
"$PY" "$SCRIPT_DIR/franka_policy_server.py" --self-check

echo
echo "==> DONE. venv ready at $VENV"
echo "    next: ./run.sh start   (then ./run.sh ping)"
