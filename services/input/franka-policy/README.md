# franka-policy — remote policy inference for the FR3

`franka-policy` drives the FR3 from a learned manipulation policy whose forward
pass runs on a remote GPU server. It is a **drop-in replacement for the teleop
leader**: the node publishes absolute joint targets on the same control topic
the VR teleop leader uses (`/{namespace}/follower/vr/joint_states`), so the
follower controller stack is completely unchanged — only the source of the
action differs.

The production contract is selected only by `profile`, never by vector shape.
Exactly two non-interchangeable contracts are supported: `droid_ft5` and
`fr3_station_rot6d10`. Both use 10D `[xyz, rot6d(6), gripper]` state and action
vectors, but their Cartesian frame and state-gripper semantics differ. A
10-dimensional checkpoint is therefore not enough to identify a model.

`droid_ft5` uses the DROID Panda-hand-compatible FK `wrist_tcp_site` frame for
state and action, applies a +0.01 m world-Z offset, and represents state/action
grippers as normalized `closed01` (0=open, 1=closed). `fr3_station_rot6d10`
uses the recorded measured Robotiq `o_t_ee` frame for state/action, applies no Z
offset, and preserves the raw Robotiq knuckle-radian state; its action gripper
is still normalized `closed01`. Before IK, an FR3 Station action is rigidly
transformed into the `wrist_tcp_site` frame. Euler, FR3 20D, and
normalized-state FR3 variants are unsupported.

> **One active source at a time.** `franka-policy` and `franka-vr` run together
> on separate source topics. `control-source-mux` grants one source exclusive
> hardware-target ownership at runtime.

## Architecture

```mermaid
flowchart LR
    subgraph host["Robot host — deployments/fr3_droid"]
        CAM["zed-camera<br/>3x ZED RGB topics"] --> NODE
        ROBOT["franka-robot<br/>robot state + gripper state"] --> NODE
        NODE["franka_policy node<br/>obs assembly → transport → chunk buffer<br/>→ action decode → QP-IK"]
        NODE -- "/fr3/source/policy/..." --> MUX["control-source-mux"]
        MUX --> FOLLOWER["joint follower controller"]
        MUX --> GRIPPER["robotiq-gripper"]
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
  (production, remote GPU server) and explicit `fake` for tests/development.
  FakeTransport echoes state as an action, so it is action-producing and is
  never production/no-hardware-safe.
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
| `{"kind": "metadata"}` | `{"protocol_version": 1, "contract_name": str, "state_dim": 10, "action_dim": 10, "checkpoint_identity": str}` |
| `{"kind": "predict", "state": float32[10], "images": {"wrist": <jpeg bytes>, "exterior_1": <jpeg bytes>, "exterior_2": <jpeg bytes>}, "task": str}` | `{"actions": float32[N, 10], "predict_ms": float}` |
| `{"kind": "reset"}` (episode start; clears server-side temporal state) | `{"ok": true}` |
| `{"kind": "ping"}` (reachability probe) | `{"ok": true}` |

Errors are returned as `{"ok": false, "error": str}`; the client raises on any
response that is not a well-formed `actions` frame. `start_policy` first checks
metadata protocol version, `contract_name`, `state_dim`, and `action_dim`
against the selected profile. Any unavailable or mismatched metadata leaves the
node disengaged and continuously publishing watchdog-safe HOLD targets.

The codec lives in `src/franka_policy/transport/base.py` and is **vendored
byte-identically** into `gpu_server/franka_policy_server.py` so the server has
zero dependency on the ROS package. Any change to the encoding must be made in
both files or the wire breaks; `tests/test_transport_contract.py` and the
server's `--self-check` guard the contract.

## Setup

### 1. Obtain a policy checkpoint

The server loads a LeRobot ACT `pretrained_model` directory and requires its
explicit contract identity. Start it with `--contract-name droid_ft5` or
`--contract-name fr3_station_rot6d10`; dimensions are read from the checkpoint,
not used to infer identity. Training data is produced by the repo's dataset pipeline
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
python franka_policy_server.py --dry-run --contract-name droid_ft5
```

Run for real:

```bash
python franka_policy_server.py \
  --ckpt /path/to/checkpoints/NNNNNN/pretrained_model \
  --contract-name fr3_station_rot6d10 \
  --bind tcp://0.0.0.0:8765
```

CLI reference:

| Flag | Default | Meaning |
|---|---|---|
| `--ckpt PATH` | — | LeRobot `pretrained_model` dir (required unless `--dry-run`) |
| `--contract-name NAME` | — | Required for real and `--dry-run` startup: `droid_ft5` or `fr3_station_rot6d10` |
| `--bind ADDR` | `tcp://0.0.0.0:8765` | Listen address; accepts `tcp://host:port`, `ws://host:port`, or `host:port` |
| `--device DEV` | `cuda` | `cuda` or `cpu` |
| `--chunk N` | `1` | Actions returned per predict; ignored with `--temporal-ensemble` |
| `--temporal-ensemble COEFF` | off | ACT temporal ensembling (e.g. `0.01`); forces single-action output |
| `--dry-run` | off | Deterministic fake actions, no model load (no GPU/torch needed) |
| `--self-check` | off | In-process wire/codec round-trip, then exit |
| `--log-level LEVEL` | `INFO` | Python logging level |

To survive reboots, first edit the systemd unit template
`gpu_server/franka-policy-inference.service`: adjust `User=`, the venv path,
and checkpoint path, and add `--contract-name droid_ft5` or
`--contract-name fr3_station_rot6d10` to `ExecStart`, matching the selected
checkpoint and deployment `profile`. Do this **before installation**; omitting
`--contract-name` causes the server to fail at startup. Installation steps are
in the file header. Only one process may bind the listen port at a time.

The port (default **8765/TCP**) must be reachable from the robot host. The
protocol is plain `ws://` (no TLS), intended for a trusted wired LAN; front it
with an SSH tunnel or TLS reverse proxy on untrusted links.

### 3. Point the deployment at the server

In [`deployments/fr3_droid`](../../../deployments/fr3_droid):

```bash
cd deployments/fr3_droid
cp .env.example .env
# edit .env:
#   GPU_INFER_ENDPOINT=ws://<your-gpu-host>:8765
```

`config_policy.yml` reads the endpoint as `${GPU_INFER_ENDPOINT}` (expanded by
the node at startup, not by the ROS parameter loader).

### 4. Start the stack

From the repo root:

```bash
task start-droid    # alias: task droid
```

This runs the RT preflight and brings up `robot`, `cameras`, `teleop`, and
`policy`; the mux starts idle and grants one source runtime ownership. See the
[deployment README](../../../deployments/fr3_droid/README.md) for host
prerequisites (RT tuning, image builds, robot unlock).

### 5. Engage the policy

From the data-collection UI: use the required `remote` GPU target, set the task
string, and use
Start/Stop. Under the hood these call
`/{namespace}/franka_policy/{start_policy,stop_policy}` and set the `task` /
`endpoint` parameters; the same services can be called directly with
`ros2 service call ... std_srvs/srv/Trigger` for headless bring-up. The arm
HOLDs its position whenever the policy is stopped.

## Configuration reference

`config_policy.yml` is mounted into the container at
`/workspace/config_policy.yml` and loaded as a ROS 2 parameter file (the `/**`
wildcard key matches the namespaced node). The deployment copy lives at
`deployments/fr3_droid/config_policy.yml`. Defaults below are the built-in
`PolicyConfig` values (`src/franka_policy/config.py`).

| Key | Default | Description |
|---|---|---|
| `namespace` | `fr3` | ROS namespace for topics and services |
| `control_hz` | `15.0` | Control tick rate; a joint target is published every tick |
| `endpoint` | empty (fail closed) | `${GPU_INFER_ENDPOINT}`, e.g. `ws://<your-gpu-host>:8765`; literal `fake` is action-producing and restricted to tests/development. Runtime-settable parameter |
| `task` | `""` | Language instruction sent with every observation. Runtime-settable parameter |
| `cadence` | `per_step` | `per_step` re-infers on every tick (DROID-faithful, matches ACT temporal ensembling; requires the server round-trip < 1/`control_hz` or the buffer underruns and the tick HOLDs). `chunked_async` re-infers only when the buffer drops below `refill_threshold` (lower load, chunk-boundary discontinuity) |
| `refill_threshold` | `0.5` | `chunked_async` only: re-infer below this fraction of the chunk horizon |
| `jpeg_quality` | `90` | JPEG quality for camera frames on the wire |
| `image_size` | `[480, 640]` | `[H, W]` the frames are resized to; must match the checkpoint's training resolution |
| `profile` | `droid_ft5` | Immutable checkpoint contract: `droid_ft5` or `fr3_station_rot6d10`; server metadata must match before Start succeeds |
| `output_mode` | `joint_target` | `joint_target`: QP-IK → absolute joint targets on the follower topic. `cartesian_pose`: skip IK, publish `PoseStamped` on `policy/target_pose` |
| `max_joint_delta` | `0.13` | Per-step joint-delta clamp (rad) on the policy IK. At 15 Hz, 0.13 rad ≈ 1.95 rad/s commanded joint speed. The node logs a warning at ≥ 0.2 (≈ 3 rad/s), which risks tripping the arm's joint-velocity reflex |
| `gripper_invert` | `true` | Invert the gripper width-percent for rigs with an inverted gripper client |
| `gripper_max_delta` | `0.25` | Per-tick gripper-delta clamp (fraction of full travel); a full open↔close ramps over ~4 ticks instead of jumping |
| `max_image_age_s` | `0.5` | Image-staleness gate: if any required camera's newest frame is older than this, the observation is rejected and the tick HOLDs (prevents running the policy on a frozen frame paired with live proprioception). `<= 0` disables the gate (bring-up only) |
| `max_state_age_s` | `0.5` | Positive monotonic-age limit for successful robot-state feedback; stale feedback invalidates actions and uses last-known finite measured-q HOLD |
| `max_gripper_age_s` | `0.5` | Positive monotonic-age limit for successful gripper feedback; stale feedback invalidates actions and uses last-known finite measured-q HOLD |
| `camera_topics` | wrist / exterior_1 / exterior_2 → ZED `rgb/image_rect_color` topics | Camera role → ROS topic map; roles must match the checkpoint's image features |

**Configuration notes:**

- **Contract-owned semantics** — `profile` fixes frame, Z offset, state
  gripper axis, and 10D rot6d layout. `gripper_invert` remains a separate
  hardware/rig setting; it converts the normalized `closed01` output at the
  Robotiq width-percent boundary.

Safety notes:

- **HOLD semantics** — after the first finite robot state, the node never stops
  publishing. Invalid/stale feedback cannot overwrite that safe measured q and
  all error ticks republish it. Before any finite state arrives, the node logs a
  rate-limited error instead of fabricating a target.
- **`max_joint_delta`** is the primary speed/safety clamp on the IK output;
  raise it cautiously and watch for the ≥ 0.2 warning in the node log.

## Troubleshooting

| Symptom | Check |
|---|---|
| Development without a GPU | Use literal `fake` only in isolated tests/development. It echoes state into an action and can produce targets, so it is not a no-hardware safety mode. Prefer the repeatable no-motion harness with no hardware consumers |
| Endpoint unreachable | `GPU_INFER_ENDPOINT` set in the deployment `.env`? Server running and port open (`ss -tlnp \| grep 8765` on the GPU host)? The backend checks reachability with a short TCP connection to the endpoint's host:port, so a green/reachable status means the port accepts connections, not that a policy server answered. The node log shows the resolved endpoint at startup |
| Node holds and logs stale camera roles | A camera stopped publishing: the `max_image_age_s` gate rejected the observation. Check `zed-camera` container logs / USB connections; the gate clears as soon as fresh frames arrive |
| Node holds and logs stale feedback | Robot state or gripper feedback exceeded its positive 0.5 s monotonic-age limit. Actions remain invalid until fresh callbacks arrive; last-known finite measured q continues HOLD |
| Robot does not move on Start | The follower controller must be in FOLLOWING mode (engage via the data-collection UI / controller-coordinator) — `start_policy` only starts action production; the follower realizes them |
| Arm stutters, log shows buffer underruns | The server round-trip exceeds the tick period. Check `predict_ms` in the server log and network latency; consider `cadence: chunked_async` or a larger server `--chunk` |
| Stack refuses to start | Host RT tuning is missing — the preflight message names the fix |
| Start fails or node HOLDs | Inspect server metadata. Its `contract_name`, `state_dim`, and `action_dim` must exactly match `config_policy.yml`'s profile; same-width contracts cannot be substituted |

## Development

```bash
# Build the image (the compose file uses services/ as its build context):
docker compose -f services/input/franka-policy/docker-compose.yml build franka-policy

# Tests (pure Python; no robot, GPU, or network needed):
pytest services/input/franka-policy/tests

# Debug shell:
docker compose -f services/input/franka-policy/docker-compose.yml run --rm franka-policy bash
```

`RMW_IMPLEMENTATION` selects the ROS middleware (default CycloneDDS; both
`rmw_cyclonedds_cpp` and `rmw_zenoh_cpp` are installed in the image).

## Validation status

Recorded 2026-07-17 using the baked `registry.localhost/labs/franka-policy:latest`
image and the repeatable localhost-only ROS harness in
`tests/test_no_motion_integration.py`:

- offline: passed — full baked-image suite, 178 tests, including deterministic
  invalid/stale HOLD and recovery coverage for both output modes
- no-motion: passed — both explicit contracts, metadata mismatch, malformed
  action, stopped policy, and continuous measured-joint HOLD for more than
  0.5 seconds; no hardware-facing node or follower controller was started
- gripper-only: not run
- arm-motion: not run
