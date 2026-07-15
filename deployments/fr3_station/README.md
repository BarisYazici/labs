# fr3_station — single FR3 VR teleop deployment

DROID-style VR (Quest) teleop + Robotiq 2F-85 + 3 ZED, recorded in labs and
exported to LeRobot v2.1 in the DROID/openpi schema. ROS 2 Jazzy; franka_ros2 v3.4.0
(libfranka 0.20.5) runs `kIgnore` on a non-RT kernel.

See the pylibfranka migration design spec and the FR3 VR teleop plan for
the rationale behind this setup.

## Quickstart (fresh machine)

1. **Clone the repo** and set up the dev environment (once per machine — see the
   [root README Prerequisites/Setup](../../README.md#prerequisites)):
   ```bash
   ./bootstrap.sh && bash
   task install:dependencies
   git submodule update --init
   ```
   Requires Docker Engine + Docker Compose, the NVIDIA container runtime (for the
   ZED cameras), and a wired Ethernet link to the robot.
2. **Configure this deployment**:
   ```bash
   cd deployments/fr3_station
   cp .env.example .env
   ```
   Edit `.env` if you need to change `DATA_ROOT`, `RMW_IMPLEMENTATION`, or
   `OCULUS_READER_IP` — defaults work for first bring-up.
3. **Apply host RT tuning** (governor, C-states, RT throttling, NIC — the
   `task start-*` preflight refuses to start without this):
   ```bash
   sudo ../common/host_rt_tune.sh
   ```
4. **Build the images once** (no auto-build on the production/compose path used by
   `task start-vr`):
   ```bash
   task build-prod       # or: task build   (dev-target images)
   ```
5. **Unlock the robot**: open Franka Desk at `https://<robot-ip>/desk`, unlock the
   brakes, and enable FCI.
6. **Start the station** from the repo root:
   ```bash
   cd ../..
   task start-vr          # alias: task vr
   ```
   This runs the shared RT/mutual-exclusion preflight, then brings the station up
   via `docker compose` (profiles `robot,cameras,teleop` from `vars.PROFILES`).
   Dashboards once containers are healthy:
   - Data Collection UI — http://localhost:4000
   - API docs (Swagger) — http://localhost:3001/docs

   For live-reload development instead (Tilt auto-builds on first run and gives a
   dashboard at http://localhost:10360), run `task start` from *inside* this
   directory (`deployments/fr3_station`) rather than `task start-vr` from the root.
7. **Record an episode**: in the Data Collection UI, select a task, press *Start
   teleoperation*, sync to the Quest pose, then start/stop recording — see the root
   README's [Using the UI](../../README.md#using-the-ui) section for the full
   step-by-step.
8. **Stop the stack** when done (from the repo root):
   ```bash
   task stop
   ```
   `task stop` (no `SERVICE=`) stops **both** `fr3_station` and `fr3_inference` —
   required before switching between them.

## Middleware (CycloneDDS now, Zenoh follow-on)
`RMW_IMPLEMENTATION` selects the bus (compose default **CycloneDDS** — every image ships it).
The Zenoh infra is kept and ready: the `zenoh-router` service sits behind the `zenoh` compose
profile, and franka-robot/franka-vr images already bundle `rmw_zenoh`. To switch once DDS is
verified: set `RMW_IMPLEMENTATION=rmw_zenoh_cpp` in `.env`, add `ros-*-rmw-zenoh-cpp` to the
remaining labs images (zed, the 4 pipeline images, coordinator, robotiq), and start with
`docker compose --profile zenoh up`.

## Bring-up (host first)
1. `sudo ../common/host_rt_tune.sh` — best-effort RT (governor, C-states, RT throttling,
   NIC). Checked automatically by the `task start-vr` / `task start` / `task start-prod`
   preflight (`_preflight` in `Taskfile.yml`) — it refuses to start if the governor
   isn't `performance` or `kernel.sched_rt_runtime_us` isn't `-1`, and also refuses to
   start while `fr3_inference` (the other deployment sharing this physical robot) is
   running.
2. Build/launch via Tilt or `docker compose up` (images per the Tiltfile/Taskfile). Runs on
   CycloneDDS by default.
3. Follow plan Task 10 (FCI handshake → joint move → VR teleop → record → export), then flip
   to Zenoh.

## Starting components (compose profiles)
Services are grouped into compose **profiles** so you can bring up only what a
session needs instead of the whole stack. The **core pipeline** has no profile and
always starts; every other service is profile-gated. The default profile set lives
in **one place**: `Taskfile.yml` `vars.PROFILES` (the Tiltfile reads it via
`read_yaml()`; do not hardcode a profile list anywhere else).

| Profile     | Services                                             | Purpose                          |
|-------------|------------------------------------------------------|----------------------------------|
| _(none)_    | data-collection, data-recorder, data-processor, data-collection-ui, migrate, postgres | Core pipeline — always runs |
| `robot`     | franka-robot, controller-coordinator, robotiq-gripper | FR3 arm + gripper control        |
| `cameras`   | zed-camera                                            | 3× ZED capture                   |
| `teleop`    | franka-vr                                             | Quest VR action source           |
| `zenoh`     | zenoh-router                                         | rmw_zenoh_cpp follow-on only      |

For remote ACT policy inference (the `policy` action source), see the separate
`deployments/fr3_inference/` deployment and its README — it shares this physical
robot and is **mutually exclusive** with `fr3_station` (enforced by the
`task start-*` RT preflight; `franka-vr` and `franka-policy` publish the same
control topic).

### Start the whole station (default profile set from `Taskfile.yml` `vars.PROFILES`)
Run from the repo root:
```
task start-vr       # alias: task vr — dev, via Tilt (live-reload)
```
Or from this directory:
```
task start          # dev, via Tilt (live-reload)
task start-prod     # prod, docker compose up -d
```
Both consume `vars.PROFILES` (currently `robot,cameras,teleop`) — the single source;
edit `Taskfile.yml` to change the default set instead of passing `COMPOSE_PROFILES`.

### Start a group of components (by profile)
```
docker compose up -d                                       # core pipeline only
COMPOSE_PROFILES=robot   docker compose up -d              # core + arm/gripper
COMPOSE_PROFILES=cameras docker compose up -d              # core + ZED cameras
task start-vr                                               # full VR station (profile set: Taskfile.yml vars.PROFILES)
COMPOSE_PROFILES=zenoh   docker compose up -d              # add zenoh-router
```

### Start a single component (by name)
Naming a service explicitly activates its profile automatically — no
`COMPOSE_PROFILES` needed — and starts just that container:
```
docker compose up -d zed-camera            # just the cameras service
docker compose up -d franka-robot          # just the arm controller
docker compose up -d controller-coordinator
docker compose up -d robotiq-gripper
docker compose up -d franka-vr             # VR teleop node alone
docker compose up -d data-recorder         # a single core service
```
(Explicitly-named services do not pull in the rest of their profile group, so add
each one you want, e.g. `docker compose up -d franka-robot robotiq-gripper`.)

### Stop / rebuild a component
```
docker compose stop franka-robot           # stop one container
docker compose down                        # stop everything started here
task build SERVICE=data-recorder           # rebuild one image (see Build note below)
```

### Build note (shared base images)
Images are prebuilt as `registry.localhost/labs/<service>:latest`; compose only
runs them. Two shared base images back the others and **must build first**:
- `ros-py-base` — common ROS 2 Jazzy + uv layer and the shared
  `/usr/local/lib/labs-entrypoint.sh`; parent of the Python services
  (data-recorder, data-processor, …).
- `franka-ros2` — prebuilt franka_ros2 v3.4.0 workspace; parent of franka-robot.

`task build` (whole stack) and Tilt build these before their dependents
automatically (Taskfile `SERVICES` order / Tiltfile `FROM`-ref DAG). Building a
dependent alone with `task build SERVICE=franka-robot` assumes its base image
already exists locally — run `task build SERVICE=ros-py-base` /
`task build SERVICE=franka-ros2` first if it doesn't.

## Hardware (auto-detected & filled 2026-06-26)
- **ZED** (`config_zed_camera.yml`): exterior_1 = ZED 2i `31535196`, exterior_2 = ZED 2i
  `38759518`, wrist = ZED-M `14147769`. Swap exterior_1/2 if left/right is physically reversed.
- **Robotiq** (`config_robotiq_gripper.yml`): `/dev/serial/by-id/usb-FTDI_USB_TO_RS-485_DAAL90NC-if00-port0`
  (FTDI behind the Dell WD19S dock). If it stops enumerating, replug at the dock / try a direct port.
- **FR3** (`config_franka_robot.yml`): `robot_ip: 172.16.0.2`, reachable on `enp0s31f6`. Tune
  `k_gains`/`d_gains` if needed.
- **Quest**: not yet connected — plug USB (or set `OCULUS_READER_IP`) before VR teleop.
- `franka-robot.dockerfile`: franka_ros2 **v3.4.0** → libfranka **0.20.5** (FCI-v10-compatible;
  0.21.2 won't handshake). Verify the handshake at bring-up; `--build-arg LIBFRANKA_VERSION=0.21.2`
  only after a robot system-image update.

## Topic flow (leader -> bridge -> follower)
The `franka-vr` node publishes the commanded, **pre-IK cartesian pose** (DROID action space) as
`geometry_msgs/PoseStamped`, plus gripper width, to the LEADER topics. The labs teleop bridge
mirrors leader -> follower; the follower copy is what gets recorded as the DROID action:
- **Action (leader -> bridge -> follower):** cartesian pose -> `/fr3/leader/vr/cartesian_pose`;
  the labs teleop bridge mirrors it to `/fr3/follower/vr/cartesian_pose`, which is recorded as
  the DROID `cartesian_position[6]` action and keys the device monitor's leader liveness.
- **Gripper (leader -> bridge -> follower):** width-percent Float32 ->
  `/fr3/leader/gripper/gripper_client/target_gripper_width_percent`; bridge ->
  `/fr3/follower/gripper/gripper_client/target_gripper_width_percent` (consumed by the robotiq
  container + recorded as `gripper_position[1]`).
- **Control (direct, not a teleop_robot):** the node runs cartesian pose through IK and publishes
  joint positions -> `/fr3/follower/vr/joint_states` — the franka_ros2 follower controller's
  input (`config_franka_robot.yml: target_topic_name`).
- **State (measured, direct):** `franka_robot_state_broadcaster` publishes the measured EE pose ->
  `/fr3/franka_robot_state_broadcaster/current_pose`, measured joints ->
  `.../measured_joint_states`, and wrench -> `.../external_wrench_in_stiffness_frame`; these
  (plus the follower gripper joint state) are the `fr3_robot` ROBOT_OBSERVER and make up
  `observation.state`.

Topics in `config_station.yml` are **absolute** so they byte-match `config_data_recorder.yml`
(the dataset-builder classifies an action topic only if it equals a recorded topic exactly).

## Camera recording (H.264 capture path)
The recorder captures each ZED view as the wrapper's **already-encoded** image_transport topic
`/<cam>/zed_node/rgb/image_rect_color/ffmpeg` (`ffmpeg_image_transport_msgs/FFMPEGPacket`, H.264)
instead of raw `bgra8` `sensor_msgs/Image` — this shrinks raw MCAPs ~40x (~80 MB/s of raw pixels
for 3 cameras → a few MB/s of H.264). Requirements:
- The ZED ffmpeg publisher runs with `tune: zerolatency` (`config_zed_camera.yml`) so there are
  no B-frames/lookahead: one packet == one frame, decode order == capture order.
- The `data-recorder` image installs `ros-jazzy-ffmpeg-image-transport-msgs` so `ros2 bag record`
  can subscribe to the typed FFMPEGPacket topic and embed its schema in the MCAP.
- The `data-processor` **packet-copies** the FFMPEGPacket stream into the processed
  `/<cam>/zed_node/rgb/compressed_video` (`foxglove.CompressedVideo`, H.264) **without
  re-encoding** — it drops leading packets before the first keyframe and preserves per-frame
  `header.stamp` capture times for reversibility/clock-sync.
- The `dataset-builder` decodes that `compressed_video` exactly as before; `config_station.yml`
  camera topics use the `.../ffmpeg` form and the manifest maps them to `.../compressed_video`.

`fr3_inference` is unchanged: inference reads the live raw RGB topics, not recordings.

## Dataset schema (openpi subset + force superset)
Per `modality.json`:
- `action` = `cartesian_position(6) + gripper_position(1)` = **7-dim** (DROID/openpi-exact),
  recorded from the follower mirror of `/fr3/leader/vr/cartesian_pose` + gripper target.
- `observation.state` = `cartesian_position(6) + gripper_position(1) + joint_position(7) +
  external_wrench(6)` = **20-dim**, measured (not commanded): `current_pose` +
  `follower/gripper/joint_states` + `measured_joint_states` +
  `external_wrench_in_stiffness_frame`. The openpi/DROID subset
  (`cartesian_position+gripper`) is the front `[0:7]`.

`external_joint_torques` is recorded to the **raw MCAP** for force tasks but is NOT in
`observation.state` yet — the builder has no handler for its message type. Add a handler or
confirm the type, then append it to the ROBOT_OBSERVER + modality, before relying on it in the
dataset.

Validate the exported `observation.state`/`action` widths against openpi `DroidInputs` at
export (plan Task 10). Gripper value scale (robotiq finger rad vs 0..1) is a verify-on-hardware item.
