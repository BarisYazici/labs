# Troubleshooting

Problem → cause → fix, for the issues you're most likely to hit bringing up `fr3_droid`.

### Gravity-comp/teleop button greyed out, or "Connection to FCI refused"

**Cause:** the Franka Control Interface (FCI) isn't enabled, or its control port (`1337`) isn't
reachable — `franka-robot`/`controller-coordinator` can't open a control connection to the arm.

**Fix:** open Franka Desk and enable FCI — see [Connect the robot](connect-robot.md). Confirm your
machine has a wired Ethernet link to the robot controller at `<robot-ip>` and that nothing else
(another host, another deployment) already holds the FCI connection.

### Robot won't move / `robot_mode` shows `USER_STOPPED`

**Cause:** a physical user-stop (e-stop) is latched, or the robot is in the wrong Desk mode.

**Fix:**

1. Release the physical user-stop if it's latched.
2. In Franka Desk, switch to **Programming mode**, jog the arm to a safe pose, then switch back to
   **Execution mode**.
3. If the container still doesn't recover, restart it:
   ```bash
   task restart-prod SERVICE=franka-robot   # from deployments/fr3_droid
   ```

!!! note
    This mirrors the root README's general error-recovery guidance: Franka errors should usually
    clear on their own; if not, drop to Programming mode, move to a safe pose, return to Execution
    mode, and restart the robot container if needed.

### Controller inactive after startup (coordinator startup race)

**Cause:** `controller-coordinator` can lose a startup race with the hardware coming up and land
in `Idle` instead of `Ready`.

**Fix:** manually trigger the `Ready` transition:

```bash
ros2 service call /fr3/controller_coordinator/get_ready std_srvs/srv/Trigger
```

The service namespace comes from `FR3.namespace: "fr3"` in
`deployments/fr3_droid/config_controller_coordinator.yml`; adjust if you've changed it. See
`services/actuators/controller-coordinator/src/controller_coordinator/README.md` in the repo for
the full Idle → Ready → Following state machine and the equivalent `start_operating`/`stop`
services.

### Camera not streaming

**Cause:** the `serial_number` in `config_zed_camera.yml` doesn't match the physical camera
plugged into that port, or a stray `ZED_Explorer` process on the host is holding the device.

**Fix:**

1. Check/set the serial for each camera entry in `deployments/fr3_droid/config_zed_camera.yml` —
   see [Connect the cameras](connect-cameras.md#finding-and-setting-a-serial-number).
2. Close any host-side `ZED_Explorer` instance that might be holding the camera.
3. Check the container's logs — it logs the serial of each camera it opens:
   ```bash
   task logs SERVICE=zed-camera
   ```
4. Verify the stream directly with the visualize helper — see
   [Connect the cameras](connect-cameras.md#verify-a-camera-is-streaming).

### Headset not detected

**Cause:** `adb` can't see the Quest — USB debugging isn't authorized, the cable/port is bad, or
(Wi-Fi mode) `OCULUS_READER_IP` doesn't match the headset's current address.

**Fix:**

1. Re-check Developer Mode / USB debugging on the headset per the DROID software-setup guide
   linked from [Connect the VR headset](connect-vr-headset.md).
2. If using Wi-Fi adb, confirm `OCULUS_READER_IP` in `deployments/fr3_droid/.env` matches the
   headset's current IP.
3. Check the container logs:
   ```bash
   task logs SERVICE=franka-vr
   ```

### `task start-droid` fails at preflight

**Cause:** the `_preflight` check refuses to start when host RT tuning has not been applied.

**Fix:**

- RT tuning not applied (`kernel.sched_rt_runtime_us` must be `-1`, cpufreq governor must be
  `performance`):
  ```bash
  sudo ../common/host_rt_tune.sh
  ```
### Episode replay does not load

**Symptoms:** the replay stays blank, the first load never finishes, or the viewer reports a
missing episode.

**Checks:**

```bash
curl http://localhost:4100/healthz
task logs SERVICE=episode-viz
```

- Replay is always available in `fr3_droid`; confirm `episode-viz` is healthy.
- Confirm `DATA_ROOT` contains the episode under `raw_episodes/` or `processed_episodes/`.
- A processed bag must contain H.264 video plus `reversibility_data` frame timestamps. Processed
  AV1 replay is not implemented.
- If `EPISODE_VIZ_PORT` is customized, restart both `episode-viz` and `data-collection-ui` so the
  UI and service use the same port.
- Delete `<DATA_ROOT>/viz_cache/<episode-id>.rrd` and retry if a prior interrupted conversion left
  an unusable derived file.

See [Review recorded episodes](review-recorded-episodes.md) for the complete workflow.

!!! tip
    Whatever the symptom, `task logs SERVICE=<name>` is the first thing to reach for — most of the
    fixes above start with reading that container's logs before changing anything.
