# fr3_droid — unified FR3 DROID runtime

This is the only production deployment for the FR3 station. It runs the complete
recording/replay pipeline, three ZED cameras, FR3, Robotiq, `franka-vr`, and
`control-source-mux` in one Compose project. `franka-policy` is opt-in (see
below). VR and, when started, policy remain running; the operator selects one
source at runtime and the mux is the only publisher to the arm and gripper
follower targets.

## Quickstart

```bash
cd deployments/fr3_droid
cp .env.example .env
sudo ../common/host_rt_tune.sh
cd ../..
task start-droid
```

The root `start-droid` target runs the RT preflight and starts profiles
`robot,cameras,teleop` — the default teleop/data-collection stack, with no
`franka-policy` container. Open the operator UI at <http://localhost:4000>.

Stop the single project with:

```bash
task stop
```

### Two start modes

- `task start-droid` (default): profiles `robot,cameras,teleop`. Covers
  teleop and data collection; does not start `franka-policy`. Each Python
  node subscribes to the 1kHz robot state at roughly one CPU core apiece, so
  skipping `franka-policy` on days without inference saves about one core.
  `control-source-mux` still runs — it is the arbitration layer between
  sources regardless of which sources are enabled, and always owns the
  follower targets.
- `task start-droid-inference`: profiles `robot,cameras,teleop,policy`. Adds
  `franka-policy` on top of the default stack. Requires
  `GPU_INFER_ENDPOINT` configured in `.env`; without a valid endpoint and
  matching model metadata, inference start fails closed. Production exposes
  only the remote target; literal `fake` is for explicit development/tests.

Both wrap the same Compose project (`deployments/fr3_droid`); the equivalent
Compose-level tasks are `task start-prod` and `task start-prod-inference` run
from `deployments/fr3_droid`.

## Runtime control ownership

- `franka-vr` publishes arm commands to `/fr3/source/vr/joint_states`, its
  existing leader action/gripper topics, and VR engaged status.
- `franka-policy` publishes to `/fr3/source/policy/...`.
- `control-source-mux` starts `idle`, validates source freshness, and alone
  publishes `/fr3/follower/vr/joint_states` plus the follower gripper target.
- Idle, switching, stale, or invalid input produces fresh measured-joint HOLD.
  The live 1 kHz controller independently latches `FAULT_HOLD` if its target
  becomes stale; it no longer shuts down the ROS process.
- Policy mode disables recording. Return to VR mode before starting an episode.
  Mode changes do not require restarting containers.

Arm and gripper health monitor the mux follower outputs. The gripper mapping
keeps its leader/follower metadata for recording and coordinator wiring, but
`bridge_enabled: false` prevents the bridge from competing with the mux.

## Quest controller UI navigation
With `ui_navigation_enabled: true` in `config_vr.yml`, the right Quest controller
can operate the Controls panel at `http://localhost:4000/collect`:

- Move the right joystick to focus the nearest enabled control. Holding it repeats
  after a short delay.
- Press **A** to click the focused control, including start/stop recording,
  save/discard review actions, gravity compensation, and recovery.
- Navigation and activation use distinct, low-volume UI sounds. Browser autoplay
  policy may require one initial pointer or keyboard interaction before audio is
  allowed.

`franka-vr` publishes discrete `left`, `right`, `up`, `down`, and `activate`
strings on `/fr3/leader/vr/ui_event`. `data-collection` relays a bounded,
sequenced backlog through `/api/v1/vr/ui-events`; the UI polls it through its
same-origin `/api/vr-ui-events` route. This path is independent of the mux-owned
arm target stream, which continues publishing HOLD while the grip is released.

Set `ui_navigation_enabled: false` to restore the legacy direct A/B
save-success/discard review controls instead.

## Camera and storage contract

All cameras grab `HD720`, publish `NATIVE` with `pub_downscale_factor: 4.0`, and
retain the live raw RGB topics needed by previews and inference. Recording is
strictly the three `/ffmpeg` topics; raw image topics must never be added to
`config_data_recorder.yml`.

Each H.264 publisher has an explicit 4,194,304 bit/s cap. Three cameras are
therefore bounded around **1.5 MiB/s** total: approximately **90 MiB/minute** or
**900 MiB/10 minutes**. Processing temporarily overlaps raw and processed
episodes, then deletes raw input only after successful conversion. Episode
replay is always available in this unified stack and uses a **2 GiB**
oldest-first cache under `${DATA_ROOT}/viz_cache`.

All pipeline services retain the `${DATA_ROOT:-../../data}` bind mounts. The
Postgres volume explicitly reuses `fr3_station_labs_postgres_data`, preserving
the existing episode database across the Compose project rename. The station ID
also remains `fr3_station`, because it identifies the physical rig and is the
database key used to show its historical episodes.

## Hardware and safety

- ROS domain: `58`
- FR3 IP: `172.16.0.2`
- RT cpuset: opt-in via `FR3_RT_CPUSET` in `.env` (recommended `6,7,14,15` on a
  tuned >=16-thread workstation); unset (no pinning) by default
- Robotiq FTDI path and all station controller gains, limits, reset pose, and
  ZED serials are retained in this directory.
- The policy profile `fr3_station_rot6d10` is a model/schema contract identifier
  and intentionally does not follow the deployment rename.

For development, run `task start` in this directory for Tilt, or use
`task build-prod` / `task start-prod` (or `task start-prod-inference` to
include `franka-policy`) for the Compose path.
