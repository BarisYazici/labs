# fr3_inference — FR3 remote policy inference deployment

Robot + gripper + cameras + the [`franka-policy`](../../services/input/franka-policy/README.md)
remote-inference action source. No data pipeline or database — this is an
inference-only stack. It shares the physical FR3 with
[`deployments/fr3_station`](../fr3_station/README.md) (VR teleop + data
collection): **never run both at once** — the `task start-*` preflight in both
deployments refuses to start while the other's containers are running, and
identical `container_name`s are the backstop.

## Environment variables (`.env`)

```bash
cp .env.example .env
```

| Variable | Default | Meaning |
|---|---|---|
| `GPU_INFER_ENDPOINT` | `fake` | Points the policy node at the inference server (`ws://<your-gpu-host>:8765`); when unset, falls back to the in-process `fake` stub transport (no GPU required) — set it in `.env` for real inference. |
| `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` | ROS 2 middleware |
| `CONTROLLER_TYPE` | `joint` | Follower controller type for `franka-robot` |

## Profiles

The default profile set is `robot,cameras,policy` — single source:
`vars.PROFILES` in [`Taskfile.yml`](Taskfile.yml).

| Profile | Services | Purpose |
|---|---|---|
| `robot` | franka-robot, controller-coordinator, robotiq-gripper | FR3 arm + gripper control |
| `cameras` | zed-camera | 3x ZED capture (NATIVE HD720) |
| `policy` | franka-policy | Remote policy action source |

## Task targets

From the **repo root**:

| Command | Effect |
|---|---|
| `task start-inference` (alias `task inference`) | Preflight (RT tuning + mutual exclusion), then `docker compose up -d` with the default profiles |
| `task stop` | Stops **both** `fr3_station` and `fr3_inference` |

From **this directory**:

| Command | Effect |
|---|---|
| `task build` | Build all images for this stack (`BUILD_TARGET=prod` for production) |
| `task start` | Same preflight + up as the root `start-inference` |
| `task stop` | `docker compose down` for this stack only |
| `task logs [SERVICE=name]` | Follow container logs |

## Quickstart

1. One-time machine setup (Docker + Compose, NVIDIA container runtime, wired
   link to the robot): see the [root README](../../README.md#prerequisites).
2. `cp .env.example .env` and set `GPU_INFER_ENDPOINT` to your inference
   server (see the [franka-policy setup guide](../../services/input/franka-policy/README.md#setup)
   for running the server).
3. Host RT tuning (checked by the start preflight):
   `sudo ../common/host_rt_tune.sh`
4. Build images once: `task build` (start targets do not build).
5. Unlock the robot in Franka Desk (`https://<robot-ip>/desk`) and enable FCI.
6. From the repo root: `task start-inference`.
7. Engage the policy from the data-collection UI (target, task, Start/Stop).
8. Done: `task stop` from the repo root.

## Configuration files

| File | Notes |
|---|---|
| `config_policy.yml` | franka-policy node config — full reference in the [service README](../../services/input/franka-policy/README.md#configuration-reference). Ships rot6d layout, `image_size: [480, 640]` |
| `config_zed_camera.yml` | Publishes the full HD720 grab (`pub_resolution: NATIVE`) so the policy node downscales 1280x720 → 480x640 exactly as at data-collection time (an upscale from a smaller publish resolution would blur frames relative to training) |
| `config_franka_robot.yml`, `config_controller_coordinator.yml`, `config_robotiq_gripper.yml` | Independent copies of the `fr3_station` files; expected to drift (e.g. collision thresholds tuned for autonomous runs) |
