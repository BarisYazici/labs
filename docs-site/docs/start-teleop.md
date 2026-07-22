# Start teleoperation

This page walks through the `fr3_droid` Quickstart end to end: configure, tune the host, build,
bring up the stack, and record your first episode.

## 1. Configure the deployment

```bash
cd deployments/fr3_droid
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
    (`kernel.sched_rt_runtime_us`) to `-1`, among other host tuning. The `task start-droid` /
    `task start` / `task start-prod` preflight checks both and refuses to start if either is unset.

## 3. Build the images

```bash
task build-prod       # or: task build   (dev-target images)
```

There's no auto-build on the production/compose path that `task start-droid` uses, so build once
before first bring-up (and again after dependency changes).

## 4. Unlock the robot

Make sure the FR3 is unlocked and FCI is enabled before bringing up the stack — see
[Connect the robot](connect-robot.md) if you haven't done this yet.

## 5. Start the station

From the **repo root**:

```bash
task start-droid          # alias: task droid
```

This runs the RT preflight, then brings the unified station up via `docker compose`
with the `robot,cameras,teleop` profiles.

!!! note "Bringing up policy inference too"
    `task start-droid-inference` (alias `task droid-inference`) is the same bring-up plus the
    `policy` profile, for stations that will run `franka-policy` inference. See
    [Run policy inference](run-policy-inference.md).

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
   failed*, or *save as successful*. You can drive this whole flow from the headset with the right
   thumbstick — see
   [Navigating the UI from the headset](connect-vr-headset.md#navigating-the-ui-from-the-headset).
6. Press **Stop teleoperation** before leaving the device.

## 7. Review the episode

Open the **Episodes** page, select the saved episode, and press **Show replay**. The first open
can take several seconds while `episode-viz` converts the MCAP; later opens use the bounded
`.rrd` cache.

See [Review recorded episodes](review-recorded-episodes.md) for viewer contents, processed-bag
requirements, and service checks.

## 8. Stop the stack

```bash
task stop
```

!!! note "`task stop` stops the unified project"
    Switch VR/policy ownership in the UI; do not restart the stack to change modes.

!!! tip
    See [Managing the stack](common-commands.md) for restarting individual containers, tailing
    logs, and shelling into a service, and [Troubleshooting](troubleshooting.md) if something
    doesn't come up cleanly.

---

Next: [Review recorded episodes](review-recorded-episodes.md){ .md-button }
