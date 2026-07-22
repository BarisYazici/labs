# franka-policy GPU inference server

Standalone (non-ROS) websocket+msgpack server that runs the ACT policy on the
GPU station and answers the labs `franka-policy` node. It is the inference
analogue of the original DROID lerobot collection zerorpc inference server
— same checkpoint loading, same `cv2.imdecode` preprocessing, same
temporal-ensemble option — but the transport is websocket + msgpack-numpy, per
the design contract §5.4 (see the remote ACT inference design notes).

The server has **zero dependency on the labs ROS package**: copy `gpu_server/`
to the GPU box and run it on its own.

## Wire protocol (§5.4)

One msgpack message per call, websocket `compression=None`, `max_size=None`.
msgpack-numpy encoding: ndarray -> `{__ndarray__, data=tobytes, dtype, shape}`.

| request | response |
|---|---|
| `{"kind":"ping"}` | `{"ok": true}` |
| `{"kind":"reset"}` | `{"ok": true}` (clears chunk queue / temporal ensembler) |
| `{"kind":"metadata"}` | `{"protocol_version":1,"contract_name":str,"state_dim":10,"action_dim":10,"checkpoint_identity":str}` |
| `{"kind":"predict","state":(10,)f32,"images":{wrist,exterior_1,exterior_2: jpeg bytes},"task":str}` | `{"actions":(N,10)f32,"predict_ms":float}` |

The server is dimension-agnostic internally, but startup requires
`--contract-name droid_ft5` or `--contract-name fr3_station_rot6d10`. Both
supported contracts use `[xyz, rot6d(6), gripper]` 10D vectors, so dimensions
cannot identify contract identity. `metadata` exposes the explicit identity and
checkpoint dimensions; the robot-side node rejects any mismatch before
prediction and remains in HOLD.

`droid_ft5` state/action poses use the DROID Panda-hand-compatible wrist TCP;
its state/action gripper is normalized `closed01`. `fr3_station_rot6d10` poses
use the recorded measured Robotiq TCP (`o_t_ee`), its state gripper is raw
knuckle radians, and its action gripper remains normalized `closed01`. Euler,
FR3 20D, and normalized-state FR3 models are unsupported.

## Train / serve image-decode parity (do NOT change)

The labs obs-builder encodes each camera frame with `cv2.imencode(".jpg", img)`
and sends the raw bytes. This server recovers pixels with
`cv2.imdecode(buf, cv2.IMREAD_COLOR)` and feeds them to the policy with **no**
`cv2.cvtColor`. This is the identical encode→decode round-trip the dataset
recorder and the old inference used, so the policy sees **bit-identical pixels**
at train and serve time. Adding a colour conversion here would break parity.

## Deploy to the GPU workstation (LAYERED venv)

This is the **proven, reproducible** path for a shared GPU box: everything
lives under `$INSTALL_ROOT` (default `$HOME`) and **nothing here mutates an
existing shared venv** (`$SHARED_SP`, read-only). Three scripts own this:
`setup_env.sh` (env bootstrap), `run.sh` (tmux lifecycle),
`franka-policy-inference.service` (optional systemd template).

```bash
# 1. from the labs checkout — copy ONLY this folder to the GPU box
rsync -az --exclude __pycache__ \
      services/input/franka-policy/gpu_server/ \
      <user>@<your-gpu-host>:~/franka_policy/gpu_server/

# 2. on the GPU box — bootstrap the dedicated, layered venv (idempotent)
ssh <user>@<your-gpu-host>
cd ~/franka_policy/gpu_server
./setup_env.sh                # default: --reuse-shared (layered, fast, proven)
#   verifies torch.cuda is True on the RTX 6000 Ada + runs the server --self-check

# 3. start the server with the checkpoint's explicit contract
~/venvs/franka_policy/bin/python franka_policy_server.py \
  --ckpt ~/checkpoints/<run>/pretrained_model \
  --contract-name fr3_station_rot6d10 \
  --bind tcp://0.0.0.0:8765
```

The legacy `run.sh` and systemd template in this folder do not yet pass the
now-required `--contract-name`; do not use them until their invocation is
updated for the selected checkpoint.

### How the env is built (`setup_env.sh`)

- **`--reuse-shared` (DEFAULT, layered):** create a dedicated venv at
  `~/venvs/franka_policy` with `python3.12 -m venv`, then layer the
  proven shared site-packages onto it **read-only** by writing a `.pth`:
  ```
  SHARED_SP=/opt/venvs/lerobot/lib/python3.12/site-packages
  NEW_SP=$(.../franka_policy/bin/python -c 'import site; print(site.getsitepackages()[0])')
  echo "$SHARED_SP" > "$NEW_SP/zz_shared_lerobot.pth"
  ```
  The shared env already provides torch 2.10.0+cu128, lerobot 0.5.1,
  opencv-headless 4.13, numpy 2.2.6, msgpack 1.2.0 — so only the one missing dep
  (`websockets`) is pip-installed into the dedicated venv. Fast (~seconds),
  isolated, and the shared env is never touched.
- **`--standalone`:** a fully self-contained venv for when the shared env is
  unavailable. Installs the cu128 torch wheel + the pinned `requirements.txt`
  (slow — downloads torch/lerobot). Same proven versions.

> Do **NOT** `pip install` into `/opt/venvs/lerobot` — it is the shared,
> read-only base. All writes stay under `~`.

### Checkpoint options

| contract | checkpoint semantics | `state_dim` / `action_dim` |
|---|---|---|
| `droid_ft5` | DROID wrist-TCP frame; normalized `closed01` state/action gripper; +0.01 m Z | 10 / 10 |
| `fr3_station_rot6d10` | measured Robotiq `o_t_ee`; raw-radian state gripper, normalized action gripper; 0 m Z | 10 / 10 |

Pass the matching explicit `--contract-name`; a shared 10D shape is not a
substitute for matching semantics.

## Run

### Direct server command
```bash
~/venvs/franka_policy/bin/python franka_policy_server.py \
  --ckpt ~/checkpoints/<run>/pretrained_model \
  --contract-name droid_ft5 \
  --bind tcp://0.0.0.0:8765 --chunk 16
```

### systemd (optional, survives reboots)
Use `franka-policy-inference.service` only after adding the matching required
`--contract-name` to its `ExecStart` (the checked-in template predates the
metadata contract). Then adjust `User=` and paths. Only one process may bind
`:8765`. Install as a system unit:
```bash
sudo cp franka-policy-inference.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now franka-policy-inference
journalctl -u franka-policy-inference -f
```
A user unit (no sudo) is documented in the file header.

## CLI

```
--ckpt PATH                lerobot pretrained_model dir (required unless --dry-run)
--contract-name NAME       required: droid_ft5 or fr3_station_rot6d10
--bind tcp://0.0.0.0:8765  also accepts host:port / ws://host:port (default 8765)
--device cuda|cpu          default cuda
--chunk N                  actions returned per predict (N,10); 1 = single (default).
                           Ignored when --temporal-ensemble is set.
--temporal-ensemble COEFF  ACT temporal ensembling (e.g. 0.01); forces 1-action output
--dry-run                  fake deterministic actions, no model load (no GPU/torch)
--self-check               in-process wire/codec round-trip, then exit
--log-level INFO
```

The labs side connects via `.env` `GPU_INFER_ENDPOINT=ws://<your-gpu-host>:8765`.

## Smoke test

No GPU, anywhere (codec + dry-run predict, no network):
```bash
python franka_policy_server.py --self-check
```

`ping` over the real wire — start a dry-run server, then probe it:
```bash
python franka_policy_server.py --dry-run --contract-name fr3_station_rot6d10 --bind tcp://0.0.0.0:8765 &
python - <<'PY'
import asyncio, functools, msgpack, numpy as np, websockets
def pa(o): return {b"__ndarray__":True,b"data":o.tobytes(),b"dtype":o.dtype.str,b"shape":o.shape} if isinstance(o,np.ndarray) else o
def ua(o): return np.ndarray(buffer=o[b"data"],dtype=np.dtype(o[b"dtype"]),shape=o[b"shape"]) if b"__ndarray__" in o else o
packb=functools.partial(msgpack.packb,default=pa); unpackb=functools.partial(msgpack.unpackb,object_hook=ua,raw=False)
async def m():
    async with websockets.connect("ws://127.0.0.1:8765",compression=None,max_size=None) as ws:
        await ws.send(packb({"kind":"ping"})); print("ping ->", unpackb(await ws.recv()))
asyncio.run(m())
PY
```

A real GPU run logs each request, e.g.:
```
... INFO franka_policy_server: predict #42 -> actions(1, 10) in 9.3 ms
```

## Firewall / ports

- Default listen port **8765/TCP** (websocket). Make sure it is reachable from
  the robot-station machine (`ws://<your-gpu-host>:8765` ping over the LAN).
  If you need to re-open it after a firewall change:
  ```bash
  sudo ufw allow from <labs-ip> to any port 8765 proto tcp
  ```
- Plain `ws://` (no TLS) — intended for a trusted wired LAN. For an untrusted
  link, front it with an SSH tunnel (`ssh -L 8765:localhost:8765 <your-gpu-host>`)
  or a TLS reverse proxy; the contract leaves TLS out of v1 (§11).
- Only **one** action source may drive the FR3 at a time; the `franka-policy`
  compose service is mutually exclusive with `franka-vr`.
