# Start teleoperation

This page walks through the `fr3_station` Quickstart end to end: configure, tune the host, build,
bring up the stack, and record your first episode.

## 1. Configure the deployment

```bash
cd deployments/fr3_station
cp .env.example .env
```

Edit `.env` for your setup:

- `DATA_ROOT` — where recorded episodes are written (defaults to `<repo>/data` if unset).
- `RMW_IMPLEMENTATION` — ROS 2 middleware; leave unset for the CycloneDDS default on first
  bring-up.
- `OCULUS_READER_IP` — only if you're using Wi-Fi adb for the headset (see
  [Connect the VR headset](connect-vr-headset.md)).

## 2. Apply host real-time tuning

!!! warning "Required — the stack refuses to start without it"
    ```bash
    sudo ../common/host_rt_tune.sh
    ```
    This sets the CPU governor to `performance` and RT scheduling runtime
    (`kernel.sched_rt_runtime_us`) to `-1`, among other host tuning. The `task start-vr` /
    `task start` / `task start-prod` preflight checks both of these and **refuses to start** if
    either isn't set — as well as refusing to start while `fr3_inference` is already running
    against the same physical robot.

## 3. Build the images

```bash
task build-prod       # or: task build   (dev-target images)
```

There's no auto-build on the production/compose path that `task start-vr` uses, so build once
before first bring-up (and again after dependency changes).

## 4. Unlock the robot

Make sure the FR3 is unlocked and FCI is enabled before bringing up the stack — see
[Connect the robot](connect-robot.md) if you haven't done this yet.

## 5. Start the station

From the **repo root**:

```bash
task start-vr          # alias: task vr
```

This runs the shared RT/mutual-exclusion preflight, then brings the station up via
`docker compose` with the `robot,cameras,teleop` profiles (`vars.PROFILES` in `Taskfile.yml`).

Once containers are healthy:

| Dashboard | URL |
|---|---|
| Data Collection UI | <http://localhost:4000> |
| API docs (Swagger) | <http://localhost:3001/docs> |

## 6. Record an episode

In the Data Collection UI:

1. **Select a task** via *Change task* (tasks are defined in `config_tasks.yml`).
2. Press **Start teleoperation**.
3. **Sync to the Quest pose**: press **Reset robot position** and keep the headset still until the
   robot(s) reach a synchronized state — the robot pose then mirrors your headset in real time.
4. **Squeeze the grip trigger** to start following (see
   [Connect the VR headset](connect-vr-headset.md#engaging-teleop) for the engage-pose warning).
5. **Record**: start/stop recording episodes as you go. After stopping, choose *discard*, *save as
   failed*, or *save as successful*.
6. Press **Stop teleoperation** before leaving the device.

## 7. Stop the stack

```bash
task stop
```

!!! note "`task stop` (no `SERVICE=`) stops BOTH robot deployments"
    This is required before switching from `fr3_station` to `fr3_inference` (or vice versa) — they
    share one physical robot and are mutually exclusive.

!!! tip
    See [Managing the stack](common-commands.md) for restarting individual containers, tailing
    logs, and shelling into a service, and [Troubleshooting](troubleshooting.md) if something
    doesn't come up cleanly.

---

Next: [Managing the stack](common-commands.md){ .md-button }
