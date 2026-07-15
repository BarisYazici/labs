#!/usr/bin/env bash
# ─────────────────────────────────────────────────────────────────────────────
# run.sh — start/stop/status/logs/ping the franka-policy inference server in tmux
#          on the GPU workstation. tmux session name: franka_infserver.
#
#   ./run.sh start [--ckpt PATH] [--bind ADDR] [--chunk N]
#   ./run.sh stop
#   ./run.sh status
#   ./run.sh logs        # tail -f the server log
#   ./run.sh ping        # localhost ws ping via the venv python
#
# Defaults (the proven M2 setup):
#   --ckpt  $INSTALL_ROOT/checkpoints/pretrained_model (pass --ckpt for your model)
#   --bind  tcp://0.0.0.0:8765
#   --chunk 1
#
# All paths are rooted at $INSTALL_ROOT (default: $HOME; override via env).
# ─────────────────────────────────────────────────────────────────────────────
set -euo pipefail

INSTALL_ROOT="${INSTALL_ROOT:-$HOME}"
VENV="${VENV:-$INSTALL_ROOT/venvs/franka_policy}"
PY="$VENV/bin/python"
SERVER_DIR="${SERVER_DIR:-$INSTALL_ROOT/franka_policy/gpu_server}"
SERVER="$SERVER_DIR/franka_policy_server.py"
LOG="${LOG:-$INSTALL_ROOT/franka_policy/server.log}"
SESSION="${SESSION:-franka_infserver}"

# default checkpoint (override with --ckpt or the CKPT_DEFAULT env var)
CKPT_DEFAULT="${CKPT_DEFAULT:-$INSTALL_ROOT/checkpoints/pretrained_model}"
BIND_DEFAULT="tcp://0.0.0.0:8765"
CHUNK_DEFAULT="1"

cmd="${1:-}"; shift || true

# ---- parse start options ----
CKPT="$CKPT_DEFAULT"; BIND="$BIND_DEFAULT"; CHUNK="$CHUNK_DEFAULT"
while [ $# -gt 0 ]; do
  case "$1" in
    --ckpt)  CKPT="$2"; shift 2 ;;
    --bind)  BIND="$2"; shift 2 ;;
    --chunk) CHUNK="$2"; shift 2 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
done

port_from_bind() {  # tcp://0.0.0.0:8765 -> 8765
  echo "$1" | sed -E 's#^[a-z]+://##; s#/.*$##; s#.*:##'
}

is_running() { tmux has-session -t "$SESSION" 2>/dev/null; }

case "$cmd" in
  start)
    if ! command -v tmux >/dev/null; then echo "tmux not installed"; exit 1; fi
    if [ ! -x "$PY" ]; then echo "venv python missing: $PY (run ./setup_env.sh)"; exit 1; fi
    if is_running; then echo "already running (tmux session '$SESSION'). use ./run.sh status"; exit 0; fi
    if [ ! -e "$CKPT" ]; then echo "WARNING: ckpt not found: $CKPT"; fi
    echo "==> starting '$SESSION'"
    echo "    ckpt : $CKPT"
    echo "    bind : $BIND"
    echo "    chunk: $CHUNK"
    echo "    log  : $LOG"
    mkdir -p "$(dirname "$LOG")"
    tmux new-session -d -s "$SESSION" \
      "$PY $SERVER --ckpt $CKPT --bind $BIND --chunk $CHUNK > $LOG 2>&1"
    sleep 1
    if is_running; then echo "started. tail logs: ./run.sh logs"; else
      echo "FAILED to start — last log lines:"; tail -n 20 "$LOG" 2>/dev/null; exit 1; fi
    ;;

  stop)
    if is_running; then tmux kill-session -t "$SESSION"; echo "stopped '$SESSION'";
    else echo "not running"; fi
    ;;

  status)
    if is_running; then
      echo "RUNNING (tmux session '$SESSION')"
      tmux list-panes -t "$SESSION" -F '  pane pid: #{pane_pid}' 2>/dev/null || true
      echo "  recent log:"; tail -n 8 "$LOG" 2>/dev/null | sed 's/^/    /'
    else
      echo "NOT running"
    fi
    ;;

  logs)
    if [ ! -f "$LOG" ]; then echo "no log at $LOG"; exit 1; fi
    tail -f "$LOG"
    ;;

  ping)
    PORT="$(port_from_bind "$BIND")"
    if [ ! -x "$PY" ]; then echo "venv python missing: $PY"; exit 1; fi
    PORT="$PORT" "$PY" - <<'PY'
import asyncio, functools, msgpack, os, numpy as np, websockets
def pa(o): return {b"__ndarray__":True,b"data":o.tobytes(),b"dtype":o.dtype.str,b"shape":o.shape} if isinstance(o,np.ndarray) else o
def ua(o): return np.ndarray(buffer=o[b"data"],dtype=np.dtype(o[b"dtype"]),shape=o[b"shape"]) if b"__ndarray__" in o else o
packb=functools.partial(msgpack.packb,default=pa)
unpackb=functools.partial(msgpack.unpackb,object_hook=ua,raw=False)
port=os.environ.get("PORT","8765")
async def m():
    uri=f"ws://127.0.0.1:{port}"
    async with websockets.connect(uri,compression=None,max_size=None) as ws:
        await ws.send(packb({"kind":"ping"}))
        print("ping",uri,"->",unpackb(await ws.recv()))
asyncio.run(m())
PY
    ;;

  *)
    echo "usage: $0 start|stop|status|logs|ping [--ckpt PATH] [--bind ADDR] [--chunk N]"
    exit 2 ;;
esac
