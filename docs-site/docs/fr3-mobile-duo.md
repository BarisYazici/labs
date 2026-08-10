# Run the fr3_mobile_duo station

`fr3_mobile_duo` is the mobile manipulation station: a TMR omnidirectional base, a vertical lift
(the *spine*), and **two** FR3v2 arms with Robotiq grippers — all driven from one Quest headset.
Everything on this page happens in `deployments/fr3_mobile_duo`.

How it differs from the `fr3_droid` station the rest of this guide describes:

- **Two arms instead of one.** Each arm (`left` / `right`) has its own controller coordinator,
  control-source mux and gripper, but a **single** `controller_manager` drives both arms *and* the
  base from one combined robot description.
- **A base and a lift you drive from the headset**, in addition to the arms.
- **No cameras and no policy inference** — the COLLECT page runs camera-less, there is no INFERENCE
  tab, and episode replay is not deployed here (see [Record episodes](#8-record-episodes)).
- **Its own ports and its own data tree**, so it never collides with `fr3_droid`.

!!! danger "Never run both stations at once"
    Both stacks use `network_mode: host`. Their ROS graphs are separated by `ROS_DOMAIN_ID`, but
    they would still fight over the same Quest adb stream, the same Robotiq serial devices and the
    same real-time CPU cores. Stop one before starting the other.

## 1. Before you start

Everything in [Prerequisites](prerequisites.md) and [Hardware Setup](hardware-setup.md) applies
unchanged — same host requirements, same `./bootstrap.sh` + `task install:dependencies` bootstrap,
same wiring rules. On top of that, this station needs:

- A wired link to **three** endpoints: the TMR base and the two arm controllers. On a real rig the
  spine's REST API lives on the base address.
- **Both arms unlocked with FCI enabled** in Franka Desk — see
  [Connect the robot](connect-robot.md).
- A Quest headset — see [Connect the VR headset](connect-vr-headset.md). Both controllers must be
  tracked and awake; this station uses both sticks and both grips.

## 2. Configure the deployment

```bash
cd deployments/fr3_mobile_duo
cp .env.example .env
```

The variables that matter:

- `FR3_BASE_IP`, `FR3_LEFT_IP`, `FR3_RIGHT_IP`, `SPINE_IP` — the four station addresses. Sim vs.
  real is *only* these values.
- `FRANKA_ROBOT_CONFIG` — `config_franka_robot.yml` for the full station (base + both arms), or
  `config_franka_robot_base_only.yml` for a base-only bring-up.
- `FAKE_GRIPPERS` — `true` against the simulator, which does not emulate Robotiq hardware.
- `DATA_ROOT` — defaults to `../../data-mobile`. Leave it separate from `fr3_droid`'s `../../data`.
- `OCULUS_READER_IP` — only for Wi-Fi adb to the headset.

!!! warning "The robot IPs also live in the robot config"
    `.env` alone is not enough: put the same three addresses into the `robot_ip` fields of
    `config_franka_robot.yml` (`BASE`, `LEFT`, `RIGHT`). Nothing substitutes them for you, so an arm
    that "won't connect" is often an address updated in one file but not the other.

## 3. Apply host real-time tuning

!!! warning "Required — the stack refuses to start without it"
    ```bash
    sudo ../common/host_rt_tune.sh
    ```
    This sets `kernel.sched_rt_runtime_us` to `-1` and the cpufreq governor to `performance`. Every
    `task mobile-duo:start` / `start-base` run checks both first and aborts if either is unset.

## 4. Build the images

```bash
task mobile-duo:build
```

This builds the shared `franka-ros2` base, the mobile variants of `franka-robot` and `franka-vr`,
the mux/coordinator/gripper services, `franka-spine`, and the operator-UI services. There is no
auto-build on bring-up, so build once before the first start and again after dependency changes.

## 5. Bring the station up

```bash
task mobile-duo:start
```

That one call starts `franka-robot-mobile`, `franka-vr-mobile`, `franka-spine`, both muxes, the
coordinators, both gripper clients **and** the operator-UI stack; from the repo root it is aliased
`task start-mobile-duo` / `task mobile-duo`. Two narrower targets exist:
`task mobile-duo:start-base` (base only, no arm controllers loaded) and `task mobile-duo:start-ui`
(operator UI only, no robot).

Once the containers are healthy:

| Dashboard | URL |
|---|---|
| Data Collection UI | <http://localhost:4001> |
| API docs (Swagger) | <http://localhost:3011/docs> |

Every port is deliberately shifted off `fr3_droid`'s (`4000` / `3001` / `3002` / `5433`) so both
rigs can share a host's network namespace.

Finally, switch the spine on from the Platform panel's **Spine** card (**Switch-On**) before you
try to jog the lift.

## 6. Operate the station

The UI is the same one described in the [Operator UI Guide](operator-ui.md), with one addition: the
COLLECT page's **Platform panel** shows one card per unit.

- **Arm cards** (`left`, `right`) — coordinator state, mux source, and **Engage** / **Stop** /
  **Fault-Reset** buttons plus a **Gravity comp** / **Recover** pair.
- **Spine card** — state and lift height in mm (display only), **Switch-On** and **Fault-Reset**.
- **Base card** — alive/stale badge and last-update age; no buttons.

Press **Engage All** to drive both arms to `FOLLOWING`, or engage one arm at a time from its card.
`Engage All` runs the arms sequentially, so a partial failure is attributable to a specific arm;
`task mobile-duo:engage` is the headless equivalent. Then drive the station from the headset:

| Input | Effect |
|---|---|
| Left grip / right grip | Engage the left / right arm |
| Left trigger / right trigger | Left / right Robotiq gripper width |
| Right stick Y / X | Base forward-back / strafe |
| Left stick X | Base yaw |
| Left stick Y | Spine lift jog (stick up ⇒ spine up) |

!!! note "The lift only moves from the headset"
    The Spine card's height readout is display-only: the left stick is the only jog control, and it
    is gated on an arm being in an operating state.

!!! tip "Standing down between takes"
    An arm card's **Stop** deactivates the follower *and* the gravity-compensation controller,
    leaving nothing claiming the arm. To park the arms without tearing the stack down, drop them to
    `READY` with the coordinator's `get_ready` instead (the deployment README has the exact
    command): the arm free-floats on gravity compensation and its FCI session stays alive. Reserve
    **Stop** for when you are about to bring the stack down anyway.

## 7. Recover from a fault

Use the arm's **Fault-Reset** button (or `task mobile-duo:fault-reset` for both arms plus the
spine) whenever an arm drops out of `FOLLOWING` or latches a fault. Release both Quest grips first
— the mux refuses to select the VR source while a grip is engaged.

On this station, fault-reset does one extra thing first. A libfranka reflex makes the arm's
`ros2_control` **hardware component** get deactivated by the `controller_manager`; its command
interfaces stop being exported, so from then on every controller switch fails with
`command interface ... is not available` no matter how often you retry, and nothing in the normal
coordinator path puts a hardware component back. So fault-reset now:

1. **Re-activates the arm's hardware component** — its name comes from
   `embodiment.platform.hardware_component` in `config_station.yml`. Skipped when the component is
   already active, so a healthy arm is never needlessly cycled.
2. Runs the normal **stop → get_ready → start_operating** cycle, which re-activates the joint
   follower controller and clears its latched fault.
3. Puts the mux back on the VR source.

!!! warning "What fault-reset cannot fix"
    A **Desk user-stop** or a **dropped FCI connection** is not a reflex — re-activating the
    hardware component will not clear it. Those need a Desk re-enable, or a restart of the
    `franka-robot` container. If fault-reset keeps failing on its `activate_hardware` step, read
    `franka-robot`'s log before pressing the button again.

## 8. Record episodes

Recording works exactly as on the droid station — pick a task, **Start teleoperation**, engage,
then **Start / Stop recording** and save or discard. Episodes land under
`${DATA_ROOT}/raw_episodes/<yyyy>/<mm>/<dd>/<episode_id>/mcap/`.

!!! note "Episodes stay raw, and replay is not available here"
    With no cameras there is no data processor, so saved episodes reach `SAVED` with their
    processed/shipped flags at their defaults — expected, not a stuck job. `episode-viz` is
    `fr3_droid`-specific and is not deployed here, so the **Show replay** workflow in
    [Review recorded episodes](review-recorded-episodes.md) covers the droid station only.

## 9. Stop the station

```bash
task mobile-duo:stop
```

!!! warning "Don't tear down with a bare `docker compose down`"
    Every service here sits behind a Compose profile, and `down` only touches *enabled* profiles: a
    bare `docker compose down --remove-orphans` prints nothing and leaves the whole stack running,
    which looks exactly like a successful teardown. Use the task target above instead.

## Troubleshooting

The [Troubleshooting](troubleshooting.md) page covers the FCI, Desk and headset symptoms that are
common to both stations. Symptoms specific to this rig:

### Engage fails right after bring-up, on both arms

**Cause:** the arms' hardware components never got a working connection, so the
`controller_manager` came up with nothing for the follower controllers to claim.

**Fix:** confirm all three endpoints were reachable *before* the stack started, then
`docker restart franka-robot-mobile` once and re-engage.

### An arm keeps dropping out of `FOLLOWING` mid-session

**Cause:** losing Quest tracking on a controller trips that arm's target watchdog, and the
coordinator drops it to `READY` as a safety transition. One arm dropping stops the whole teleop
flow, and the UI does not currently explain why.

**Fix:** keep both controllers awake and inside the headset's tracking view, then **Fault-Reset**
the affected arm.

### The Spine card says "ROS unreachable"

**Cause:** the spine's ROS services are hanging or timing out — but its REST API may still be
answering underneath.

**Fix:** check the spine's REST state endpoint (`https://<spine-ip>/spine/api/state`) directly
before concluding the spine is down. A valid REST response with an unreachable card is the known
split-brain case, not a contradiction.

### `migrate-mobile` shows `Up` instead of `Exited (0)`

**Cause:** not a failure — the migration container runs under a live-reload watcher, so it stays up
after applying migrations. Confirm success in its logs, not by exit status.

!!! tip
    As on the droid station, `task mobile-duo:logs SERVICE=<name>` is the first thing to reach for.
    See [Managing the stack](common-commands.md) for the general log/restart/shell workflow.
