# franka-policy — remote policy inference for the FR3

`franka-policy` drives the FR3 from a learned manipulation policy whose forward
pass runs on a remote GPU server. It is a **drop-in replacement for the teleop
leader**: the node publishes absolute joint targets on the same control topic
the VR teleop leader uses (`/{namespace}/follower/vr/joint_states`), so the
follower controller stack is completely unchanged — only the source of the
action differs.

Data and action conventions follow DROID: the policy consumes a proprioceptive
state plus multi-camera RGB and emits **absolute Cartesian end-effector pose
actions** with a gripper command. Two layouts are supported, selected by
`action_space`: the 7-dim `[xyz, roll-pitch-yaw, gripper]` euler layout, or the
10-dim `[xyz, rot6d(6), gripper]` layout using the wrap-free Zhou et al. 6D
rotation encoding. State and action always share the same layout.

> **One action source at a time.** `franka-policy` and `franka-vr` publish the
> same control topic and drive the same physical robot. Never run both — the
> `task start-*` preflight enforces this at the deployment level.

## Architecture

```mermaid
flowchart LR
    subgraph host["Robot host — deployments/fr3_inference"]
        CAM["zed-camera<br/>3x ZED RGB topics"] --> NODE
        ROBOT["franka-robot<br/>robot state + gripper state"] --> NODE
        NODE["franka_policy node<br/>obs assembly → transport → chunk buffer<br/>→ action decode → QP-IK"]
        NODE -- "/fr3/follower/vr/joint_states" --> FOLLOWER["joint follower controller"]
        NODE -- "gripper width-percent (Float32)" --> GRIPPER["robotiq-gripper"]
    end
    NODE <-. "websocket + msgpack<br/>${GPU_INFER_ENDPOINT}" .-> SERVER["GPU inference server<br/>gpu_server/franka_policy_server.py<br/>LeRobot ACT checkpoint"]
```

- **ROS 2 node** (`src/franka_policy/policy_inference_node.py`) — a fixed-rate
  control tick (`control_hz`, default 15 Hz) publishes a joint target **every
  tick**: the follower's watchdog shuts the controller down on a stale stream,
  so when no policy action is available (policy stopped, chunk-buffer underrun,
  network stall, stale camera frame) the tick publishes a HOLD target instead
  of skipping the publish. A decoupled inference worker assembles the
  observation (JPEG-encoded camera frames at `image_size` + state vector +
  task string), calls the transport, and fills an action chunk buffer that the
  tick consumes one action at a time.
- **Action decode** — each absolute-Cartesian action is converted to a bounded
  joint target through the shared QP-IK solver from the
  [`franka_ik`](../../libs/franka_ik) library (the same IK the VR teleop path
  uses), with a per-step joint-delta clamp (`max_joint_delta`). With
  `output_mode: cartesian_pose` the node skips the IK and publishes the target
  pose (`PoseStamped`) on `/{namespace}/policy/target_pose` for a Cartesian
  controller to realize instead. Gripper handling is identical in both modes:
  rate-limited (`gripper_max_delta`), clipped to `[0, 1]`, optionally inverted.
- **Transports** (`src/franka_policy/transport/`) — `websocket_msgpack`
  (production, remote GPU server) and `fake` (in-process echo stub, no network;
  selected by the literal endpoint value `fake`).
- **GPU server** (`gpu_server/franka_policy_server.py`) — standalone, non-ROS
  Python process that loads a LeRobot ACT checkpoint and answers over
  websocket + msgpack. See [`gpu_server/README.md`](gpu_server/README.md).
- **Runtime control** — `std_srvs/Trigger` services
  `/{namespace}/franka_policy/start_policy` and
  `/{namespace}/franka_policy/stop_policy` engage/disengage the policy (the arm
  HOLDs while disengaged); the `task` and `endpoint` ROS parameters are settable
  at runtime via `set_parameters`. The data-collection UI drives all of these
  (inference target selection, task string, start/stop).

## Wire protocol

One msgpack message per call over a websocket opened with `compression=None`
and `max_size=None`. Payloads use a msgpack-numpy encoding (no pickle):

```
ndarray            -> {b"__ndarray__": true, b"data": <raw tobytes>,
                       b"dtype": <numpy dtype.str>, b"shape": <tuple>}
numpy scalar       -> {b"__npgeneric__": true, b"data": <python scalar>,
                       b"dtype": <numpy dtype.str>}
```

| Request | Response |
|---|---|
| `{"kind": "predict", "state": float32[7\|10], "images": {"wrist": <jpeg bytes>, "exterior_1": <jpeg bytes>, "exterior_2": <jpeg bytes>}, "task": str}` | `{"actions": float32[N, 7\|10], "predict_ms": float}` |
| `{"kind": "reset"}` (episode start; clears server-side temporal state) | `{"ok": true}` |
| `{"kind": "ping"}` (reachability probe) | `{"ok": true}` |

Errors are returned as `{"ok": false, "error": str}`; the client raises on any
response that is not a well-formed `actions` frame. The action width `K` in
`(N, K)` must be 7 (euler) or 10 (rot6d) and must match the configured
`action_space`.

The codec lives in `src/franka_policy/transport/base.py` and is **vendored
byte-identically** into `gpu_server/franka_policy_server.py` so the server has
zero dependency on the ROS package. Any change to the encoding must be made in
both files or the wire breaks; `tests/test_transport_contract.py` and the
server's `--self-check` guard the contract.

## Setup

### 1. Obtain a policy checkpoint

The server loads any LeRobot ACT `pretrained_model` directory whose
`observation.state` feature is 7-dim (euler) or 10-dim (rot6d). Training data
is produced by the repo's dataset pipeline
([`services/pipeline/dataset-builder`](../../pipeline/dataset-builder) converts
recorded episodes to the LeRobot format); training itself is standard LeRobot
ACT and out of scope here.

### 2. Run the inference server on the GPU machine

Copy `gpu_server/` to the GPU host (it is self-contained — no ROS, no labs
package) and install its dependencies (`gpu_server/requirements.txt`, or see
`gpu_server/setup_env.sh`). Smoke-test the wire layer without a GPU or
checkpoint:

```bash
python franka_policy_server.py --self-check     # in-process codec round-trip
python franka_policy_server.py --dry-run        # serves deterministic fake actions
```

Run for real:

```bash
python franka_policy_server.py \
  --ckpt /path/to/checkpoints/NNNNNN/pretrained_model \
  --bind tcp://0.0.0.0:8765
```

CLI reference:

| Flag | Default | Meaning |
|---|---|---|
| `--ckpt PATH` | — | LeRobot `pretrained_model` dir (required unless `--dry-run`) |
| `--bind ADDR` | `tcp://0.0.0.0:8765` | Listen address; accepts `tcp://host:port`, `ws://host:port`, or `host:port` |
| `--device DEV` | `cuda` | `cuda` or `cpu` |
| `--chunk N` | `1` | Actions returned per predict; ignored with `--temporal-ensemble` |
| `--temporal-ensemble COEFF` | off | ACT temporal ensembling (e.g. `0.01`); forces single-action output |
| `--dry-run` | off | Deterministic fake actions, no model load (no GPU/torch needed) |
| `--self-check` | off | In-process wire/codec round-trip, then exit |
| `--log-level LEVEL` | `INFO` | Python logging level |

To survive reboots, install the systemd unit template
`gpu_server/franka-policy-inference.service` (adjust `User=`, the venv path,
and the checkpoint path for your machine — installation steps are in the file
header). Only one process may bind the listen port at a time.

The port (default **8765/TCP**) must be reachable from the robot host. The
protocol is plain `ws://` (no TLS), intended for a trusted wired LAN; front it
with an SSH tunnel or TLS reverse proxy on untrusted links.

### 3. Point the deployment at the server

In [`deployments/fr3_inference`](../../../deployments/fr3_inference):

```bash
cd deployments/fr3_inference
cp .env.example .env
# edit .env:
#   GPU_INFER_ENDPOINT=ws://<your-gpu-host>:8765
```

`config_policy.yml` reads the endpoint as `${GPU_INFER_ENDPOINT}` (expanded by
the node at startup, not by the ROS parameter loader).

### 4. Start the stack

From the repo root:

```bash
task start-inference    # alias: task inference
```

This runs the RT/mutual-exclusion preflight (refuses to start while
`fr3_station` is running) and brings up the `robot`, `cameras`, and `policy`
compose profiles. See the
[deployment README](../../../deployments/fr3_inference/README.md) for host
prerequisites (RT tuning, image builds, robot unlock).

### 5. Engage the policy

From the data-collection UI: pick the inference target (`remote` for the GPU
server, `fake` for the no-hardware stub), set the task string, and use
Start/Stop. Under the hood these call
`/{namespace}/franka_policy/{start_policy,stop_policy}` and set the `task` /
`endpoint` parameters; the same services can be called directly with
`ros2 service call ... std_srvs/srv/Trigger` for headless bring-up. The arm
HOLDs its position whenever the policy is stopped.

## Configuration reference

`config_policy.yml` is mounted into the container at
`/workspace/config_policy.yml` and loaded as a ROS 2 parameter file (the `/**`
wildcard key matches the namespaced node). The deployment copy lives at
`deployments/fr3_inference/config_policy.yml`. Defaults below are the built-in
`PolicyConfig` values (`src/franka_policy/config.py`).

| Key | Default | Description |
|---|---|---|
| `namespace` | `fr3` | ROS namespace for topics and services |
| `control_hz` | `15.0` | Control tick rate; a joint target is published every tick |
| `endpoint` | `fake` | `${GPU_INFER_ENDPOINT}`, e.g. `ws://<your-gpu-host>:8765`; the literal value `fake` selects the in-process stub transport. Runtime-settable parameter |
| `task` | `""` | Language instruction sent with every observation. Runtime-settable parameter |
| `cadence` | `per_step` | `per_step` re-infers on every tick (DROID-faithful, matches ACT temporal ensembling; requires the server round-trip < 1/`control_hz` or the buffer underruns and the tick HOLDs). `chunked_async` re-infers only when the buffer drops below `refill_threshold` (lower load, chunk-boundary discontinuity) |
| `refill_threshold` | `0.5` | `chunked_async` only: re-infer below this fraction of the chunk horizon |
| `jpeg_quality` | `90` | JPEG quality for camera frames on the wire |
| `image_size` | `[480, 640]` | `[H, W]` the frames are resized to; must match the checkpoint's training resolution |
| `action_space` | `euler` | `euler` (7-dim) or `rot6d` (10-dim) state/action layout; **must match the served checkpoint** |
| `output_mode` | `joint_target` | `joint_target`: QP-IK → absolute joint targets on the follower topic. `cartesian_pose`: skip IK, publish `PoseStamped` on `policy/target_pose` |
| `max_joint_delta` | `0.13` | Per-step joint-delta clamp (rad) on the policy IK. At 15 Hz, 0.13 rad ≈ 1.95 rad/s commanded joint speed. The node logs a warning at ≥ 0.2 (≈ 3 rad/s), which risks tripping the arm's joint-velocity reflex |
| `gripper_invert` | `true` | Invert the gripper width-percent for rigs with an inverted gripper client |
| `gripper_max_delta` | `0.25` | Per-tick gripper-delta clamp (fraction of full travel); a full open↔close ramps over ~4 ticks instead of jumping |
| `ee_z_offset` | `0.0` | World-Z calibration (m) added to the commanded target position, compensating table-height differences vs. the training scene |
| `max_image_age_s` | `0.5` | Image-staleness gate: if any required camera's newest frame is older than this, the observation is rejected and the tick HOLDs (prevents running the policy on a frozen frame paired with live proprioception). `<= 0` disables the gate (bring-up only) |
| `camera_topics` | wrist / exterior_1 / exterior_2 → ZED `rgb/image_rect_color` topics | Camera role → ROS topic map; roles must match the checkpoint's image features |

**Configuration notes:**

- **`gripper_invert` node default vs. deployment config** — the node's runtime parameter fallback is `false` (policy_inference_node.py:75), but the shipped `deployments/fr3_inference/config_policy.yml` explicitly sets it to `true` for the FR3 gripper orientation; the documented setup path is unaffected.

Safety notes:

- **HOLD semantics** — the node never stops publishing. Disengaged, underrun,
  stale-image, and decode-failure ticks all republish a hold target, so the
  follower watchdog stays fed and the arm freezes in place rather than drifting
  or faulting.
- **`max_joint_delta`** is the primary speed/safety clamp on the IK output;
  raise it cautiously and watch for the ≥ 0.2 warning in the node log.

## Troubleshooting

| Symptom | Check |
|---|---|
| Bring-up without a GPU | Select the `fake` inference target (endpoint value `fake`): a fully in-process stub that echoes the observed pose back as a single-step action — the arm holds its pose while every ROS-side code path runs. It is 7-dim only, so use `action_space: euler` with it. Alternatively run the real server with `--dry-run` to exercise the actual websocket wire |
| Endpoint unreachable | `GPU_INFER_ENDPOINT` set in the deployment `.env`? Server running and port open (`ss -tlnp \| grep 8765` on the GPU host)? The backend checks reachability with a short TCP connection to the endpoint's host:port, so a green/reachable status means the port accepts connections, not that a policy server answered. The node log shows the resolved endpoint at startup |
| Node holds and logs stale camera roles | A camera stopped publishing: the `max_image_age_s` gate rejected the observation. Check `zed-camera` container logs / USB connections; the gate clears as soon as fresh frames arrive |
| Robot does not move on Start | The follower controller must be in FOLLOWING mode (engage via the data-collection UI / controller-coordinator) — `start_policy` only starts action production; the follower realizes them |
| Arm stutters, log shows buffer underruns | The server round-trip exceeds the tick period. Check `predict_ms` in the server log and network latency; consider `cadence: chunked_async` or a larger server `--chunk` |
| Stack refuses to start | `fr3_station` is running (mutual exclusion) or host RT tuning is missing — the preflight message names the fix |
| Wrong action width (`expected actions (N,7\|10)` or shape errors) | `action_space` does not match the served checkpoint (7-dim euler vs 10-dim rot6d) |

## Development

```bash
# Build the image (context is services/input so shared libs are reachable):
docker compose -f services/input/franka-policy/docker-compose.yml build

# Tests (pure Python; no robot, GPU, or network needed):
pytest services/input/franka-policy/tests

# Debug shell:
docker compose -f services/input/franka-policy/docker-compose.yml run --rm franka-policy bash
```

`RMW_IMPLEMENTATION` selects the ROS middleware (default CycloneDDS; both
`rmw_cyclonedds_cpp` and `rmw_zenoh_cpp` are installed in the image).
