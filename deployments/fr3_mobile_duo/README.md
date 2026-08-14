# fr3_mobile_duo

Quest 3 teleop of the Franka mobile platform: TMR omnidirectional base, spine lift, two FR3v2
arms with Robotiq grippers. **One** `controller_manager` drives all three `ros2_control`
hardware components over the upstream combined `mobile_fr3_duo` URDF.

`fr3_droid` is a separate stack on `ROS_DOMAIN_ID=58` with its own images; this one uses **59**.
Never run both at once on the same host.

> **Episode replay is not supported on this rig yet.** `episode-viz` is fr3_droid-specific: it
> reads the hardcoded `/fr3/...` topic names (`mcap_episode_reader.py:62-75`) and the `fr3_link*`
> URDF, and degrades silently to an empty scene on anything else. It is therefore not deployed
> here and no port is reserved for it. Parameterizing it for non-`fr3` namespaces is deferred.

## Images

| image | base | built by |
|---|---|---|
| `franka-ros2:jazzy-73a1501` | `ros:jazzy-ros-base` | `services/base/franka-ros2` (`franka-ros2-jazzy` target) |
| `franka-robot:mobile` | `franka-ros2:jazzy-73a1501` | `services/actuators/franka-robot` (`franka-robot-mobile`) |
| `franka-vr:mobile` | `ros:jazzy-ros-base` | `services/input/franka-vr` (`franka-vr-mobile`) |
| `franka-spine:latest` | `franka-ros2:jazzy-73a1501` | `services/actuators/franka-spine` |

## Control mapping (drone style)

| Input | Effect |
|---|---|
| Left grip | engage left arm |
| Right grip | engage right arm |
| Left trigger / right trigger | left / right Robotiq width |
| Right stick Y | base `vx` (forward / back) |
| Right stick X | base `vy` (strafe; stick right ⇒ base right) |
| Left stick X | base `wz` (yaw; stick right ⇒ turn right) |
| Left stick Y | spine lift jog (stick up ⇒ spine up) |

## Bring-up

```bash
cp .env.example .env    # set the three robot IPs + SPINE_IP
task mobile-duo:build
task mobile-duo:start        # or: task mobile-duo:start-base for phase 1
task mobile-duo:engage       # arms -> FOLLOWING, muxes -> vr
task mobile-duo:fault-reset  # after a spine fault or an arm FAULT_HOLD
```

### Order matters: sim before stack

Learned live during 2026-08-06 operator sessions: bringing the docker stack up **before** the sim
is up caused an outright engage failure that looked like a stack bug from inside the UI/`engage.sh`
(the actual cause was starting `franka-robot-mobile` before the sim had a bridge for it to attach
to — `ros2_control_node`'s hardware components never got a working UDP connection, so
`controller_manager` came up with nothing for the follower controllers to claim, and every
`Engage`/`Engage All` afterwards failed downstream with no obvious link back to bring-up order).
The order that avoided this on later sessions:

1. **Sim first**, from the `libfranka-sim-mobile-duo` checkout (a separate repo, not this one):

   ```bash
   sudo ip addr add 127.0.0.11/8 dev lo 2>/dev/null
   sudo ip addr add 127.0.0.12/8 dev lo 2>/dev/null
   sudo ip addr add 127.0.0.13/8 dev lo 2>/dev/null   # only needed with --spine
   FRANKA_SIM_BACKEND=gpu python -m franka_sim.run_server --mobile-duo \
     --scene-urdf /path/to/mobile_fr3_duo.urdf --mesh-root /path/to/franka_description \
     --bind left=127.0.0.11 --bind right=127.0.0.12 --bind base=127.0.0.10 --spine
   ```

   `FRANKA_SIM_BACKEND=gpu` moves Genesis's physics step onto the CUDA device — the mobile-duo
   scene's real-time-paced loop otherwise saturates one CPU core (~107%) and falls behind wall
   clock while the GPU sits idle (`franka_sim.franka_genesis_sim.resolve_gs_backend`). The
   **first** `gs.init(gpu)` call in the process pays a one-time CUDA/Taichi JIT compile, on top of
   Genesis's own scene cold-compile (see "Genesis cold-compile time" under **Known limitations**
   below) — budget for a pause on first launch, not just the cold-compile time.
2. **Wait for all three FCI bridges** (`left`, `right`, `base`) to be listening in the sim's own
   log before touching the docker stack. Starting early is exactly the failure mode above.
3. **`docker restart franka-robot-mobile` once**, even after a clean sim-first bring-up. This is
   the same recovery action already documented below for the sim-fidelity gaps ("standing down to
   `IDLE` drops the sim's arm connections", the fault-reset `SIGPIPE`) — running it once as a
   matter of course, rather than only after something breaks, was cheaper live than diagnosing a
   half-attached `controller_manager`.
4. **Spine switch-on** — `curl -X POST http://localhost:3011/api/v1/spine/switch-on` or the
   Platform panel's Spine card **Switch-On** button (see **Operator UI** below).
5. **Engage** — from the arm cards / `Engage All` in the UI, or `task mobile-duo:engage` /
   `scripts/engage.sh` headlessly.

**Tuning knob.** Arm feel under load is `libfranka-sim-mobile-duo`'s `FR3_JOINT_DAMPING`
(`franka_sim/franka_genesis_sim.py`; Nm·s/rad, one scalar applied to all 7 joints or 7
comma-separated values; default `5.0`, calibrated against a logged real-robot `joint_impedance`
run). A live 2026-08-06 GPU session running the arms near real time (RTF≈1) found the feel
noticeably compliant/impedance-like; the operator's on-the-spot note was "suggest damping 0.5" —
recorded here verbatim since it was not resolved in that session whether that meant the literal
`FR3_JOINT_DAMPING` env var or a damping-ratio concept, and it was not adopted as a new default.
Treat it as a starting point for whoever next tunes feel on a robot day, not a verified value.

To stand down without tearing the stack down, park the arms with **`get_ready`**, not `stop`:

```bash
docker exec -i franka-robot-mobile bash -lc \
  'source /opt/ros/jazzy/setup.bash && source /workspace/src/install/setup.bash && \
   for a in left right; do ros2 param set /$a/control_source_mux active_source idle; \
                           ros2 service call /$a/controller_coordinator/get_ready std_srvs/srv/Trigger {}; done'
```

This drops each arm from `FOLLOWING` to `READY`: the follower controller is deactivated and the
`safe_gravity_compensation_controller` takes the arm instead, so the arm stays claimed and its FCI
active-control session stays alive. Each arm free-floats on gravity compensation with the repelling
limit torques. Both muxes go `idle` and keep streaming measured HOLD, so when you re-engage the
follower controllers never see a stale target.

**Do not use `controller_coordinator/stop` to park the arms.** `stop` deactivates *both* the follower
and the gravity-compensation controller, leaving nothing claiming the arm's torque interfaces — which
against `libfranka-sim` tears down the arm connections entirely and needs a
`docker restart franka-robot-mobile` to recover. See "Standing down to `IDLE` drops the sim's arm
connections" under **Known limitations (robot-day)** below for the full story. `stop` is the right
call only when you are about to tear the stack down anyway.

> **Never run `fr3_droid` at the same time.** Both stacks are `network_mode: host`. They use
> different `ROS_DOMAIN_ID`s (58 vs 59) so the ROS graphs stay separate, but they would compete for
> the same Quest adb stream, the same Robotiq serial devices and the same RT cores. Container names
> are deliberately distinct (`franka-robot-mobile`, `franka-vr-mobile`,
> `controller-coordinator-mobile`) so a stale container from one stack cannot be mistaken for the
> other, and `scripts/verify_fr3_droid_unchanged.sh` asserts that no name is shared.

## Operator UI

`task mobile-duo:start` (the `start` target in this deployment's own `Taskfile.yml`, aliased
`task start-mobile-duo` / `task mobile-duo` at the repo root) brings the UI up together with the
robot: its `PROFILES` default is `robot,teleop,spine,ui`, so one `docker compose up -d` starts
`franka-robot-mobile`, `franka-vr-mobile`, `franka-spine`, the muxes/coordinators, **and**
`postgres-mobile` / `migrate-mobile` / `data-collection-mobile` / `data-collection-ui-mobile` /
`data-recorder-mobile` in the same call. `task mobile-duo:start-ui` starts only the `ui` profile
(the operator-UI/data-collection stack, no robot) — useful for UI-only iteration.

Open the UI at **`http://localhost:4001`** (redirects to `/collect`).

| Port | Service | Why shifted off `fr3_droid` |
|---|---|---|
| `3011` | data-collection (backend API) | `fr3_droid` owns `3001` |
| `3012` | data-recorder | `fr3_droid` owns `3002` |
| `4001` | data-collection-ui | `fr3_droid` owns `4000` |
| `5434` | postgres | `fr3_droid` owns `5433` |

`DATA_ROOT` defaults to `../../data-mobile`, a tree separate from `fr3_droid`'s `../../data`. This
is not just port hygiene: `fr3_droid`'s `config_data_processor.yml` runs with
`delete_raw_episode: true`, so if the two stacks pointed at the same `DATA_ROOT`, `fr3_droid`'s
data-processor would delete this rig's raw episodes once it finished processing its own — there is
no data-processor on this rig to race it (see "Episodes stay raw" below), but the deletion would
still happen from the other stack's side. There is deliberately no `EPISODE_VIZ_PORT` here: episode
replay is not deployed on this rig (see the note at the end of this section).

**Platform panel.** The COLLECT page's Platform panel has three card types, one per declared unit:

- **Arm cards** (one per `left`/`right`) — coordinator state badge, mux source, and
  **Engage** / **Stop** / **Fault-Reset** buttons, plus a per-arm **Gravity comp** / **Recover**
  pair (the same `RobotRecovery` control `fr3_droid` has, made arm-aware via `?arm=`).
- **Spine card** — state badge, lift height in mm (**display-only**: the only way to move the
  lift is the Quest left stick through `franka-vr-mobile`'s lift-jog module; there is no UI jog
  control), and **Switch-On** / **Fault-Reset** buttons.
- **Base card** — alive/stale badge and last-update age; no buttons (the base has no operator
  action beyond driving it with the Quest).

**`Engage All`** runs a sequential per-arm loop (left, then right), awaiting each arm's own
`/api/v1/arms/{name}/engage` call before moving to the next, so a partial failure — one arm
engages, the other doesn't — is attributable to the specific arm rather than reported as one
opaque failure.

There is **no INFERENCE tab** on this rig: `config_station.yml`'s `embodiment.platform.inference`
is `false`, which unmounts the entire inference router server-side (`/api/v1/inference/*` 404s,
no `InferenceService` is ever constructed) — the nav item is hidden as a consequence of that, not
the other way around.

`scripts/engage.sh` and `scripts/fault_reset.sh` remain the headless equivalents of the
**Engage All** button and the arm/spine **Fault-Reset** buttons, for scripted or Quest-less
bring-up.

**Spine ROS/REST split brain.** A spine card reading `ROS unreachable` means the spine's ROS
services (`switch_on`, `get_state`, `get_position`) are hanging or timing out — its REST API may
still be answering underneath. Check with `curl -k https://$SPINE_IP/spine/api/state` before
concluding the spine itself is down; a REST response there while the card still says `ROS
unreachable` is the split-brain case (observed live 2026-08-06), not a contradiction.

**Episodes stay raw.** This rig has no cameras, so there is nothing for a data-processor to
transcode — `deployments/fr3_mobile_duo/docker-compose.yml` does not run one, and
`config_data_processor.yml` in this directory is intentionally dormant future-proofing (it sets
`require_cameras: false` for whenever a processing step is wired up, but nothing reads it yet).
Recorded episodes land under `${DATA_ROOT}/raw_episodes/<date>/<episode_id>/mcap/` and reach
`status: SAVED` with `processed`/`shipped` staying `DEFAULT` — there is no forever-`PROCESSING`
hang from an absent processor, verified end-to-end in the Task 17 sim gate (see "Verified in
simulation" below).

> **Episode replay is not supported on this rig yet.** `episode-viz` is fr3_droid-specific: it
> reads the hardcoded `/fr3/...` topic names (`mcap_episode_reader.py:62-75`) and the `fr3_link*`
> URDF, and degrades silently to an empty scene on anything else. It is therefore not deployed
> here and no port is reserved for it. Parameterizing it for non-`fr3` namespaces is deferred.

## Robot-day checklist

Three manual browser checks that came out of the Task 13 review and still need a live backend to
verify (a real multi-arm rig, or a mocked `/api/v1/platform` + action endpoints) — carry these into
the first real robot day:

1. **`Engage All` failure modes.** With one arm's coordinator stopped and, separately, with the
   backend itself down, confirm `Engage All` surfaces a visible error on the affected arm's card
   (not just in devtools' network tab), keeps going for the other arm, and clears its "Engaging…"
   state and re-enables the button afterward either way.
2. **Error-surfacing round-trip.** Drive a 404 (unknown arm name) and a ROS-down 503/500 through
   Engage / Stop / Fault-Reset / Switch-On and confirm each renders its error text on the
   corresponding card, using the real browser render, not just the JSON response.
3. **`fr3_droid` `RobotRecovery` single click.** On `fr3_droid` (the single-arm rig, standalone
   parameterless button, not this rig's per-arm ones), confirm one click of Robot Recovery still
   behaves as before the platform-registry refactor — this rig's per-arm buttons reuse the same
   component, so a regression here would be shared.

## Topic map

Completed incrementally during sim validation: base rows in Task 11 Step 12, arm rows in Task 13
Step 9, mux/gripper/coordinator rows in Task 20 Step 12, lift rows in Task 24 Step 13 (partial —
see "Verified in simulation" below). The architectural summary lives in `docs/ARCHITECTURE.md`
§2.8.

| Topic | Type | Publisher | Consumer |
|---|---|---|---|
| `/swerve_drive_controller/cmd_vel` | `geometry_msgs/TwistStamped` | `franka-vr` base module, 15 Hz | `franka_mobile::SwerveDriveController` |
| `/swerve_drive_controller/cmd_vel_out` | `geometry_msgs/TwistStamped` | swerve controller (limited) | diagnostics |
| `/swerve_drive_controller/odom` | `nav_msgs/Odometry` | swerve controller | diagnostics |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_publisher` ← `franka/joint_states` | `robot_state_publisher` |
| `/left_franka_robot_state_broadcaster/robot_state` | `franka_msgs/FrankaRobotState` | `left_franka_robot_state_broadcaster`, 1000 Hz | policy/inference, safety |
| `/right_franka_robot_state_broadcaster/robot_state` | `franka_msgs/FrankaRobotState` | `right_franka_robot_state_broadcaster`, 1000 Hz | policy/inference, safety |
| `/left_franka_robot_state_broadcaster/current_pose` | `geometry_msgs/PoseStamped` | `left_franka_robot_state_broadcaster`, 1000 Hz | diagnostics, teleop |
| `/left_joint_follower_controller/state` | `std_msgs/String` | `left_joint_follower_controller` (active only) | diagnostics |
| `/right_joint_follower_controller/state` | `std_msgs/String` | `right_joint_follower_controller` (active only) | diagnostics |
| `/left/follower/vr/joint_states` | `sensor_msgs/JointState` | Task 16 control-source mux | `left_joint_follower_controller` hardware target |
| `/right/follower/vr/joint_states` | `sensor_msgs/JointState` | Task 16 control-source mux | `right_joint_follower_controller` hardware target |
| `/<arm>_franka_robot_state_broadcaster/measured_joint_states` | `sensor_msgs/JointState` (best-effort QoS) | that arm's state broadcaster, 1000 Hz | diagnostics. Carries **exactly that arm's 7** `<arm>_fr3v2_jointN` — see "Per-arm robot_state scoping" below |
| `/<arm>/source/vr/joint_states` | `sensor_msgs/JointState` | `franka-vr` arm pipeline, 15 Hz | that arm's `control_source_mux` |
| `/<arm>/source/vr/engaged` | `std_msgs/Bool` | `franka-vr` arm pipeline, 15 Hz | that arm's `control_source_mux` — **also the gate on selecting `vr`**: the mux refuses the switch unless this flag is fresh (≤`max_source_age_s`) *and* false |
| `/<arm>/source/policy/joint_states` | `sensor_msgs/JointState` | *(nothing — no `franka-policy` on this stack)* | that arm's mux; the freshness check makes `policy` permanently unselectable here |
| `/<arm>/leader/gripper/gripper_client/target_gripper_width_percent` | `std_msgs/Float32` | `franka-vr` trigger | that arm's mux (VR gripper source) |
| `/<arm>/follower/gripper/gripper_client/target_gripper_width_percent` | `std_msgs/Float32` | that arm's mux | `robotiq-gripper-<arm>` |
| `/<arm>/follower/gripper/joint_states` | `sensor_msgs/JointState` | `robotiq-gripper-<arm>` | diagnostics |
| `/<arm>/control_source_mux/status` | `std_msgs/String` | that arm's mux, 15 Hz | operator / diagnostics. `active_source=<idle\|vr\|policy> state=<idle\|switching\|active\|degraded> [reason=...]` |
| `/<arm>/controller_coordinator/state` | `std_msgs/String` | `controller-coordinator-mobile` (one node per arm) | `franka-vr` base gate, operator. `IDLE`/`READY`/`SYNCING`/`FOLLOWING` |
| `/franka_spine_node/move_absolute` | `franka_spine_msgs/action/MoveAbsolute` | `franka-vr` lift module (Task 24: substitute driver, see below) | `franka-spine` action server |
| `/franka_spine_node/move_absolute/_action/feedback` | action feedback, `feedback.current_position` (m) | `franka-spine` | operator / lift module |
| `/franka_spine_node/get_position` | `franka_spine_msgs/srv/GetPosition` | lift module (poll, 2 Hz) + operator probes | `franka-spine` |

Services (one set per arm, all `std_srvs/srv/Trigger`):
`/<arm>/controller_coordinator/get_ready`, `/<arm>/controller_coordinator/start_operating`,
`/<arm>/controller_coordinator/stop`. `active_source` is a **parameter**, not a service:
`ros2 param set /<arm>/control_source_mux active_source vr`.

### Per-arm robot_state scoping

`franka_robot_state_broadcaster` upstream builds its joint-name list from **every** revolute joint in
`robot_description`. That is correct for a single-hardware-component model (`fr3_droid`) but wrong
here: one `controller_manager` serves the combined `mobile_fr3_duo` URDF, which has 15 revolute
joints (7 left + 7 right + `rocker_arm_joint`). Both arms then published all 15 as their own, reading
8 doubles past the end of `franka::RobotState::q` — and the control-source mux, which requires
"exactly seven finite positions", rejected **every** robot_state at 1 kHz, so `measured_q` never
populated and the `/<arm>/follower/vr/joint_states` HOLD stream never published at all.

`services/base/franka-ros2/patches/0003-scope-robot-state-joints-to-this-arm.patch` scopes the list to
the component's own `<arm_prefix>_<robot_type>_jointN` joints and throws if the filter matches
nothing. It is a no-op for `fr3_droid` (`fr3_joint1..7` already match). Rebuild
`franka-ros2:jazzy-73a1501` **and** `franka-robot:mobile` after touching it.

### Async hardware overruns

All three hardware components (`TmrHardware`, `left_`/`right_FrankaHardwareInterface`) are
`is_async="true"`, so each runs its own `read()`/`write()` thread through
`realtime_tools::AsyncFunctionHandler` at 1 kHz. When that handler has overrun management on it
**skips** the cycles it missed (`next_iteration_time += overrun_count * period`), which turns a
1–4 ms scheduling hiccup into *dropped FCI cycles* and trips libfranka's
`communication_constraints_violation` reflex on the arms.

The upstream mobile xacros already wrote `manage_overruns="false"` on the `<async>` tag, but
`ros2_control`'s `component_parser` never parsed that attribute and
`hardware_component_interface.cpp` never forwarded it, so every async component silently ran with
the `AsyncFunctionHandlerParams` default (`manage_overruns = true`). The `controller_manager`
`overruns: {manage: false, print_warnings: false}` key in `mobile_follower_controllers.yaml`
covers only the CM's own loop (`sleeping_policies.cpp`), not the components.

Two patches close this:

* `services/base/franka-ros2/patches-ros2-control/0001-parse-manage-overruns-async-attribute.patch`
  teaches `component_parser` the `manage_overruns` attribute, carries it on `HardwareAsyncParams`
  (default `true` — upstream behaviour unless the URDF says otherwise) and forwards it to
  `AsyncFunctionHandlerParams`. Applied to `/workspace/src/ros2_control`, which is a separate
  vcs-imported repo and therefore has its own `COPY`/`git apply` step in the dockerfile.
* `services/base/franka-ros2/patches/0004-async-overruns-off-and-is-async-forced.patch` sets
  `print_warnings="false"` alongside the existing `manage_overruns="false"` in
  `franka_arm.ros2_control.xacro` and `tmrv0_2.ros2_control.xacro` (the warning is logged *from*
  the 1 kHz async thread), and makes `franka_bringup/urdf/mobile_fr3_duo.urdf.xacro` pass
  `is_async="true"` unconditionally to all three components (arg default flipped to `true` as
  well), so no synchronous component is reachable from this launch path.

Both only touch `is_async=true` code paths, so `fr3_droid` (`franka_arm.urdf.xacro`,
`is_async=false`) is unaffected. Rebuild `franka-ros2:jazzy-73a1501` **and**
`franka-robot:mobile` after touching either.

### Follower collision avoidance (capsules, not a box)

The follower's client-side safety layer used to guard an axis-aligned **cartesian workspace box** on
the end-effector, inherited verbatim from DROID/polymetis. That box is upright-single-arm geometry:
it is expressed in the arm's *own* base frame, and on this carriage each arm base is rotated ~52°
off the carriage vertical (`mount_transform` below), so the same six numbers slice diagonally
through the reachable workspace while guarding neither hazard that actually exists here — the other
arm, and the spine column standing behind both. `cartesian_box_active: false` in
`mobile_follower_controllers.yaml` switches it off (the limits stay in the file, unused, so a
bring-up A/B is a one-line flip) and `collision_avoidance:` replaces it.

**The model.** The same nine-capsule FR3 approximation
`safe_gravity_compensation_controller` already carries (`base_column`, `shoulder`, `upper_arm`,
`elbow`, `forearm`, `wrist1..3`, `hand`), evaluated by the same saturated spring plus
normal-direction damping (`franka_follower_controllers::safety_reflex::capsuleReflex`, gains
`stiffness: 200.0 / activation_distance: 0.05 / damping: 20.0`). Two new pair sets:
own-arm-capsule × other-arm-capsule, and own-arm-capsule × static obstacle — 96 pairs per arm.

**Authority budget (`scale` / `tau_max`).** `capsuleReflex` saturates each *pair* at
`k·2·d_active` = 20 N, but nothing bounds the *sum*, and a sweep over the real FR3 kinematics found
up to 49 pairs active at once — 780 N summed, 303 N·m on a single joint. That rails the follower's
own `torque_limits` clamp, at which point the command stops depending on the teleop target at all,
and a *persistent* geometric rail is the exact shape that trips libfranka's torque-discontinuity
reflex. So the summed repulsion torque gets the same two-stage budget
`safe_gravity_compensation_controller` applies to its safety torque: `scale: 0.2` then a per-joint
`tau_max: [20,20,20,20,3,3,3]`. Effective ceiling `scale·tau_max` = `[4,4,4,4,0.6,0.6,0.6]` N·m —
under 5% of `torque_limits`, so the repeller is a firm nudge, never an override. The clamp is
per-joint and symmetric, so it only ever reduces magnitude and cannot invert a push.

**Cross-arm symmetry.** `libfranka`'s `franka::Model` is arm-local — every pose it returns is in
*that* arm's base frame and it knows nothing about the carriage — so each follower claims the
sibling arm's `<prefix>/robot_model` + `/robot_state` state interfaces (non-exclusive, and one
`controller_manager` serves all three components) and maps its capsules through a **constant**
transform composed once at configure time from the two `mount_transform` blocks. Both arm bases are
bolted to the same carriage, so that transform never depends on lift height, base pose or joint
angles, and the RT thread never does a TF lookup. Each controller applies **only its own half** of a
pair: the sibling's reaction comes from the sibling's own instance running the mirrored computation.
The damping term uses the own-side point velocity only (this instance does not claim the other arm's
joint-velocity interfaces), which under-damps rather than over-damps — the conservative direction.

**The spine column is a static obstacle.** The real lift firmware has no reliable height feed
(`get_position` 404s; the action server streams feedback only while it is moving), so instead of
trusting a height the obstacle covers the column's swept extent over the **whole** 0–0.85 m travel:
two parallel capsules, radius 0.156 m, at `y = ±0.07525`, `x = -0.25375`, spanning
`z ∈ [-1.000, 1.061]` in `mount_link`. Those numbers are derived in a comment block in
`mobile_follower_controllers.yaml` from the xacro joint chain and the collision mesh's bounding box
(0.2725 × 0.3010 × 1.111 m); the two-capsule split exists because a single half-diagonal capsule
would have swallowed the arm bases.

That conservatism is **not free, and not negligible**. Because the column is modelled everywhere it
could be at any lift height, the field intrudes noticeably into the region behind and below the
arms: over randomly sampled reachable configurations, 20.7% have at least one capsule inside the
field and 15.5% are penetrating it, worst case −0.246 m. With the authority budget above the wall is
soft and bounded (≤ 4 N·m on the big joints, 0.6 N·m on the wrist) rather than a hard stop, so the
practical effect is a growing resistance when reaching back, not a refusal. Expect to feel it, and
expect the first powered run to be a tuning session. The `z` extent is the obvious thing to tighten
the day a trustworthy lift-height source exists — at that point the capsule can shrink to the
column's actual instantaneous extent instead of its union.

`base_column` is excluded from both column pairs *and* from the sibling arm's `base_column`: it lies
on the joint-1 rotation axis, so its point Jacobian is identically zero — a contact there can only
ever contribute zero torque, while permanently latching as "active" and pinning the `min_gap`
telemetry below (the two `base_column`s are rigid on one carriage and read as −0.0796 m apart
forever).

**Telemetry.** Each follower publishes `~/collision_state` at 10 Hz —
`min_gap=… active=… max_tau=… cross_arm=on|off pairs=…` — on the same RT-safe
trylock + preallocated-`snprintf` pattern as `safe_gravity`'s `~/safety_state`. It is a separate
topic from `~/state` on purpose: that one carries the controller-coordinator's
`FOLLOWING`/`HOLDING` contract and must stay single-purpose.

**Fail-safe and single-arm degraded mode.** Enabling the cross-arm half makes a follower *claim* the
sibling's `robot_model`/`robot_state` state interfaces, and those only exist once that arm's hardware
component reaches CONFIGURE — the `controller_manager` hard-rejects an activation listing an
unavailable interface, so **a powered-off or unreachable sibling FR3 would otherwise block this
arm's follower from activating at all**. Hence:

* `collision_avoidance.cross_arm.enabled` is *not* in the static YAML. `mobile_follower.launch.py`
  emits it from the `cross_arm_collision` launch argument (default `true`), so the two files stay
  disjoint and the outcome is deterministic (a key present in both would resolve to the static
  value, because rclcpp applies `parameter_overrides` after the spawner's `--params-file`).
* **To run one arm with the other powered off**, bring the stack up with
  `cross_arm_collision:=false` — in practice
  `LAUNCH_ARGS="cross_arm_collision:=false" docker compose --profile robot up franka-robot`
  (`LAUNCH_ARGS` is passed through by the compose file and the shared entrypoint; it is empty by
  default, so `fr3_droid`'s command line is unchanged). Both followers then claim only their own
  arm's model, activate normally, and keep the spine-column repeller and every joint reflex. Only
  arm-vs-arm is lost — which is exactly the hazard that does not exist when one arm is dead.
  Confirm with `ros2 topic echo /left_joint_follower_controller/collision_state`: `cross_arm=off`.
* If the interfaces exist but cannot be assigned, or the sibling's model returns a non-finite pose
  mid-run, the follower logs once (edge-triggered), releases whatever it partially took, and keeps
  running with the arm-vs-arm half off. Losing one repeller beats losing the arm.

**Unvalidated on hardware.** The geometry, transforms, authority budget and RT behaviour are covered
by `test/test_collision_avoidance.cpp` (Eigen-only, real mount numbers), but no gain here has been
felt on a robot. Treat the first powered run as a tuning session, and watch the **follower's own**
`~/collision_state` while doing it — `safe_gravity`'s `~/safety_state` `min_gap` observes a
*different* quantity (that controller's own-arm self-collision pairs only) and says nothing about
arm-vs-arm or arm-vs-column. Suggested order: arms inactive, walk each arm by hand toward the column
and then toward its sibling under `safe_gravity_compensation_controller`, watching the follower's
`min_gap` and `active` count track the real clearance; only then activate the follower and repeat at
low `scale`.

## Tuned values

**Per-arm mount rotation (`arm.<key>.base_rotation_rpy` in `config_vr.yml`).** The FR3 duo mount
holds each arm at a general angle, not an axis-aligned 90° multiple, so these are read verbatim
from the description rather than guessed or re-derived from a xacro grep. Source: `franka_description`
@ `72baf5b` (`git rev-parse HEAD` inside `franka-robot:mobile`), file
`robots/fr3_duo/fr3_duo_mount/kinematics.yaml`:

| arm | `rpy` (radians) |
|---|---|
| left | `[-0.89334809, -0.17456074, -0.46334506]` |
| right | `[ 0.89334809, -0.17456074,  0.46334506]` |

`R = Rz(yaw) @ Ry(pitch) @ Rx(roll)` (URDF `<origin rpy>` convention) is this arm's base frame
expressed in the **nominal frame N**, where N ≡ the platform `base_link` — the upright frame
`rmat_reorder` maps the headset into. The platform is assumed **level**: base tilt (uneven floor,
suspension sag) is not modelled anywhere in this stack.

The correction is applied on **both sides of VRPolicy**, and both halves are required:

1. **Before** `VRPolicy.forward()`, the measured robot pose (`robot_state["cartesian_position"]`,
   i.e. `O_T_EE` in `<arm>_link0`) is rotated **by `R`** into N
   (`franka_vr.arm_pipeline.rotate_pose_to_nominal`). VRPolicy computes
   `pos_action = target_pos_offset − robot_pos_offset`, and its `target_pos_offset` is a hand delta
   in N — so the robot offset it subtracts must be in N too. Feeding the arm-frame pose mixes two
   frames inside that one subtraction; the `Rᵀ` in step 2 then over-rotates the feedback term, the
   correction degenerates to a no-op at steady state (the arm moves by the raw N-frame *numbers* in
   its own frame), and at mount angles ≥ 90° the error dynamics `ė = −K·Rᵀ·e` go marginal/divergent.
2. **After** `VRPolicy.forward()`, `Rᵀ` is applied to the action's linear `[0:3]` and angular
   `[3:6]` parts (`franka_vr.arm_pipeline.apply_base_rotation`) — after `rmat_reorder`, before the
   IK, which solves in the arm frame. With both deltas in N the subtraction is coherent and steady
   state is `Rᵀ @ (hand delta)` in arm coordinates, which is what a rotated mount should track.

Joint positions/velocities and the gripper are frame-agnostic and are never rotated; the IK and the
follower keep working entirely in the arm frame. `info["target_cartesian_position"]` comes back out
of VRPolicy in N, so it is rotated back with `rotate_pose_from_nominal` before publishing — the
`PoseStamped` on `arm.<key>.cartesian_topic` is stamped `frame_id: <arm>_link0` and must agree with
it. The identity rotation (fr3_droid, single arm) short-circuits both steps, so that path is
unchanged. `tests/test_arm_pipeline.py` pins the closed-loop behaviour, including a regression fence
against reverting to the post-VRPolicy-only wiring.

`rmat_reorder` stays the global VR-convention value `[-3, -1, 2, 4]` for both arms — the ~-10° pitch
shared by both arms proves the mount rotation is a general rotation, which a signed permutation
cannot express. Hardware validation in Task 25 Stage 4 refines these numbers only if they prove
wrong; re-read `kinematics.yaml` rather than guessing if the description commit ever moves.

### Rotation reference frame (`arm.<key>.spatial_rotation`, both arms `true`)

`VRPolicy` measures the hand **rotation** delta in one of two frames. Stock DROID uses the frame the
controller was gripped in at engage (`vr_to_global_mat`), which conjugates the command by that hold:
for a hand rotation `w` in N and a hold `p` in N, the arm is commanded `inv(p) · w · p`, so the same
wrist motion drives a different axis depending only on how you were holding the controller.
`spatial_rotation: true` measures it in the **headset** frame instead — the same spatial reference
the translation channel already uses (`rmat_reorder` and nothing else) — leaving the command as `w`,
independent of the hold.

The mirrored duo mount needs this because the operator's two hands are held **mirrored**, so a
hold-relative mapping gives the two arms mirrored errors and the left arm "feels reversed". At a
plausible ±30° yaw / ±20° roll mirrored hold, the same physical wrist motion is commanded about axes
that disagree **left vs right** by 56° (hand roll), 71° (pitch) and 40° (yaw) with the flag off, and
by 0° with it on. `tests/test_vr_rotation_frame.py` pins both.

Two consequences: the headset is now the spatial reference for **rotation as well as translation**,
so it must stay on and facing the workspace (a doffed or turned headset rotates the whole mapping);
and the `RJ`/`LJ` joystick-press "reset orientation / redefine forward" becomes a **no-op** in this
mode, since forward is the headset's, not the controller's. `stock_mapping: true` always wins and
keeps the DROID-faithful hold-relative rotation, and fr3_droid leaves `spatial_rotation` at its
`false` default so its validated single-arm feel is byte-identical.

**No values were re-tuned during the Task 20 phase-2 gate.** Steps 6-8, 10 and 11 of that gate
(per-arm grip engage, motion direction, single-arm parity, base gate, drive-while-engaged) all need a
physical Quest and could not run — `franka-vr-mobile` exits with `Device not found` and restart-loops
without one, exactly as Tasks 11/13 recorded. `rmat_reorder` and `base_rotation_rpy` therefore still
hold their shipped, description-derived values above; they are confirmed only by construction, not by
observed motion. This is a **PENDING-HUMAN** item for Task 25 Stage 4.

### Impedance Jacobian frame (`jacobian_frame`, both arms `flange`)

This rig has **no grippers fitted** — both arms end at the bare FR3 flange, and the Robotiq units
are a later bolt-on. So `mobile_follower_controllers.yaml` evaluates the 1 kHz impedance Jacobian at
`jacobian_frame: "flange"` with `tcp_z_offset: 0.0`, for both `left_` and `right_joint_follower_controller`.

fr3_droid stays on the DROID/polymetis parity setting (`jacobian_frame: "tcp"`, `tcp_z_offset: 0.1034`,
i.e. `panda_hand_tcp` = flange + 0.1034 m) in the shared `follower_controllers.yaml`, and that file is
untouched. The 0.1034 m offset only makes sense with a Panda hand on the flange; with nothing fitted it
maps `cartesian_stiffness: [750, 750, 750, 15, 15, 15]` through a lever arm that is not on the robot.
`parseJacobianFrame` leaves `apply_tcp_offset` false for `"flange"`, so `tcp_z_offset` is never read —
it is pinned at `0.0` rather than deleted so the restore stays a local, two-line edit and so flipping
the frame back cannot silently reinstate the Panda-hand number.

**This changes the impedance feel and is PENDING-HUMAN re-validation.** `Kp = Jᵀ Kx J` is a different
matrix at the flange than at flange + 0.1034 m, so both tracking stiffness and the wrist's apparent
inertia shift. Re-run the grip-follow step plus a slow wrist-only sweep on hardware before trusting the
gains; nothing in sim exercises this (see "Verified in simulation").

Restore recipe when the Robotiq grippers go on — per arm, both keys:

```yaml
jacobian_frame: "tcp"
tcp_z_offset: <measured flange -> Robotiq jaw-centre distance, metres>
```

Do **not** reuse `0.1034`: that is the Panda hand's `flange->panda_hand_tcp` offset and carries no
information about Robotiq geometry. Measure the fitted adapter + gripper stack on the rig.

Separately, the `hand` collision capsule (`frame: "flange"`, `p_b: [0, 0, 0.10]`, `radius: 0.09`, in all
four capsule tables) is *already* sized for a gripper: it covers 0.19 m past the bare flange and begins
repelling 0.24 m out with `activation_distance: 0.05`. That is left exactly as-is — padding around empty
air is the conservative direction and can never let a real contact through, at the cost of some midline
reach between the two arms. Retune it against the measured Robotiq envelope when the grippers are
fitted, not before.

## Known limitations (robot-day)

- **Each arm's Desk end-effector frame is robot-side state that nothing here can set.** Teleop IK
  controls the **flange** (`franka_ik`'s `wrist_site` sits on `fr3_link8`, zero offset), but the pose
  it closes the loop on is `O_T_EE` = flange · `F_T_EE`, and `F_T_EE` comes from Franka Desk. It
  survives reboots and is per-robot, so the two arms can silently disagree. A non-zero offset `d` is
  a lever arm the loop cannot see: reorienting the wrist swings the measured point by up to `2d`
  while the flange stays put, and the P-law chases a displacement that never happened. This rig's
  recorded Desk value was `flange + 0.174 m`, which is **0.35 m** of phantom travel at the bound;
  a stock Franka Hand's `0.1034 m` is 0.21 m. Only the translation matters — a constant EE-frame
  rotation (the Hand's −45°) cancels exactly in the world-relative `quat_diff`.

  With no tool fitted, set **both** arms' Desk end-effector to none/identity. `franka_vr` now reads
  `f_t_ee` off each arm's `FrankaRobotState` and logs it on first state message (and on change): an
  `info` line when it is zero, a `warning` naming the offset and the phantom travel when it is not,
  plus a separate `warning` when the two arms disagree. Check that line at bring-up before judging
  how tracking feels — it is the one failure mode here that no config file in the repo records.

- **Collision thresholds are unverified in sim.** `libfranka-sim`'s `SetCollisionBehavior` handler
  (`franka_sim_server.py` ~688-712) parses and ACKs the per-arm `SetFullCollisionBehavior` call
  the launch file makes at bring-up, but does not enforce the thresholds against anything in the
  physics step — the sim will accept and report success for any values without actually reacting
  to a simulated collision. Collision-threshold behavior (FCI reflex stops, error codes) remains
  unverified until tested on real hardware.

- **Standing down to `IDLE` drops the sim's arm connections.** `controller_coordinator/stop`
  deactivates *both* the follower and the gravity-compensation controller, so nothing claims the
  arm's torque interfaces any more. Against `libfranka-sim` the next `read()` then fails with
  `libfranka: UDP receive: Timeout` on both arms, `controller_manager` reports
  "Error while attempting mode switch when deactivating controllers in read cycle!", and both arm
  hardware components fall to `unconfigured` (the state broadcasters and `joint_state_broadcaster`
  go `inactive` with them). `docker restart franka-robot-mobile` fully recovers — all three
  components return to `active` and all eight controllers come back. The sim does not implement
  libfranka's active-control **stop** handshake, so this is believed to be a sim-fidelity gap
  rather than a stack defect; real FCI behaviour on a full stand-down is unverified. This is why the
  **Bring-up** section's stand-down recipe uses `get_ready` — it keeps the gravity-compensation
  controller claiming the arm, so the active-control session survives. Reserve `stop` for when you
  are about to tear the stack down anyway.

- **`docker compose down` is a silent no-op without `COMPOSE_PROFILES`.** Every service in this
  deployment sits behind a profile, and Compose v2's `down` only touches services in the *enabled*
  profiles — `--remove-orphans` does not change that. `docker compose down --remove-orphans` on its
  own prints nothing and leaves the whole stack running, which looks exactly like a successful
  teardown. Always tear down with the profiles set:
  `COMPOSE_PROFILES=robot,teleop,spine docker compose down --remove-orphans`.

- **A dropped UDP cycle on one arm can leave `libfranka-sim`'s physics state permanently
  corrupted for that bridge, surviving a `docker restart franka-robot-mobile`.** Observed during
  the Task 24 phase-3 gate: with the sim freshly up (no faults yet), `engage.sh`'s
  `start_operating` sequence hit a `libfranka: UDP receive: Timeout` on the left arm's
  `FrankaHardwareInterface` (a >1 s scheduling stall on the async read cycle —
  `controller_manager` logged "Overrun detected! ... missed cycles: 1015" immediately before it).
  `controller_manager` deactivated `left_FrankaHardwareInterface` and its dependent controllers, as
  designed. Unlike the `stop`-vs-`get_ready` case above, `docker restart franka-robot-mobile` did
  **not** recover it: the sim log showed a burst of tens of thousands of
  `Error in UDP transmission: float too large to pack with f format` errors (a value in that
  bridge's `franka_sim_server.RobotState` had gone non-finite/out-of-range for `struct.pack`'s
  `f` format), and every subsequent reconnect attempt failed hardware init with either
  `libfranka: UDP receive: Timeout` or `libfranka: incorrect object size`. The corruption lives in
  the shared Genesis scene state (or that bridge's per-connection framing), not in the ros2_control
  side, so only a **full sim process restart** (not a client-side reconnect) cleared it. This is a
  sim-fidelity gap, not a stack defect — nothing in `franka-robot`, the coordinator, or the mux
  needed a code change — but it means "the sim froze/stalled once" is not always self-healing the
  way "arm parked with `stop`" is. Recovery recipe: kill the `run-franka-sim-server` process, redo
  the DNAT rule if using it for the spine, and restart the sim (expect a full cold Genesis
  recompile, not just a reconnect).

- **Genesis cold-compile time is not a fixed constant and can vary by 3x+ under host thermal
  throttling.** The Task 24 gate's first cold compile of the combined mobile-duo scene took ~24
  minutes; after the corruption above forced a second cold compile, that one had not finished
  after ~85 minutes. `/sys/class/thermal/thermal_zone*/temp` showed core temperatures up to 99°C
  and `scaling_cur_freq` as low as 800 MHz (max 4.8 GHz) during the second compile despite the
  `performance` governor being active — consistent with, though not proven to be the sole cause
  of, the slowdown. Budget substantially more than "a few minutes" for a *second* cold compile in
  the same session, especially right after a long first one on a laptop-class CPU.

- **`migrate-mobile` never exits 0; it stays `Up` and watches for file changes.** The `migrate`
  image runs under `air` (Go live-reload), which keeps the process alive after a successful
  migration instead of exiting. `docker ps` will show it `Up`, not `Exited (0)`; confirm success
  via its logs (`docker logs migrate-mobile`, look for `Migrations applied successfully!`) instead
  of exit status.

- **`fault_reset_arm`'s `get_ready` step can crash the shared `ros2_control_node` (`SIGPIPE`,
  exit `-13`) after a target-watchdog `FAULT_HOLD`, taking down both arms and the base.** See the
  2026-08-06 gate entry below for the full repro and evidence. Not fixed as part of that
  (verification-only) task; needs its own root-cause investigation.

- **Per-controller VR tracking loss trips the target joint follower controller's watchdog fault,
  the same `FAULT_HOLD` as above.** Observed live 2026-08-06 (GPU session): a controller dropping
  Quest tracking mid-teleop faulted its arm 5 times (right) / 3 times (left) in 30 minutes. Keep
  every engaged controller awake and in the headset's tracking view. A single arm dropping stops
  the **whole** teleop workflow — this is by design (the coordinator's automatic
  `FOLLOWING -> READY` is a safety transition, not a bug), but the UI currently gives no
  explanation for *why* it stopped; surfacing the stop reason + a recover affordance in the UI is
  tracked as a follow-up, not fixed here.

- **The spine's ROS services can hang while its REST API keeps answering.** Observed live
  2026-08-06: the Platform panel's Spine card read `ROS unreachable` (`switch_on`/`get_state`/
  `get_position` all timing out) while `curl -k https://$SPINE_IP/spine/api/state` still returned
  a valid state. Treat a `ROS unreachable` spine card as inconclusive on its own — check the REST
  endpoint directly before concluding the spine itself is down (see the "Spine ROS/REST split
  brain" note under **Operator UI** above; `PlatformService`'s `SPINE_SPLIT_BRAIN_HINT` bakes the
  same check into every failed spine action's error message).

## Verified in simulation

- **Phase 1 (base only), 2026-08-05 — PASSED** (Task 11). Six-direction swerve base drive
  verified end-to-end against `libfranka-sim` in `--mobile-duo` mode with `config_franka_robot_base_only.yml`.
  Quest-dependent live-stick steps PENDING-HUMAN.

- **Phase 2 (base + both arms), 2026-08-05 — PASSED (sans-Quest scope)** (Task 20). Both arms
  independently reach `FOLLOWING` under one `controller_manager`; per-arm `robot_state` isolation
  proven after fixing the upstream `FrankaRobotState` OOB read (patch 0003); synthetic source
  injection drove each arm through its own mux to the sim with no cross-talk; the HOLD-stream
  safety property (mux degrades to measured-HOLD on source loss without faulting the controller)
  verified live. Per-arm grip engage, motion direction, single-arm parity, base gate and
  drive-while-engaged all need a physical Quest and are PENDING-HUMAN.

- **Phase 3 (base + both arms + spine lift), 2026-08-06 — PARTIAL: Steps 1-5 PASSED, Steps 6-13
  BLOCKED** (Task 24). The sim was brought up in `--mobile-duo --spine` mode (self-signed cert,
  `--spine-port 8443` DNAT'd to the client-mandated `443`); all 8 containers reached their expected
  states except `franka-vr-mobile`, which cannot start without a physical Quest (`Device not found`,
  restart-loops before it can log its `arm pipelines` / `base module enabled` / `lift module
  enabled` announcements — same PENDING-HUMAN precedent as Tasks 11/13/20/23). The spine stub
  served real HTTPS (`curl -k https://$SPINE_IP/spine/api/state` / `/position-mm`) and
  `/franka_spine_node/get_position` returned a seeded value with no `get_position failed` warnings.
  With both coordinators `IDLE`, a substitute lift driver (the real `LiftJogController` from
  `franka_vr.lift_jog`, run standalone against the live `move_absolute` action and `get_position`
  service — the same "stand in for franka-vr" technique Task 20 used for the arms) held axis
  `+1.0` (stick "up") for 3 s and confirmed **zero** goals sent and the position unchanged at
  `0.0`, proving the operating-state gate holds even without a live `franka-vr` process to read a
  real stick. Immediately after `engage.sh`'s `start_operating` call, the left arm's
  `FrankaHardwareInterface` hit a `libfranka: UDP receive: Timeout` (see Known limitations) that a
  container restart could not clear because the sim's own physics/socket state for that bridge had
  corrupted; the ensuing full sim-process restart's cold Genesis compile did not finish within the
  session (~85 minutes, see Known limitations). Steps 6-13 (jog cadence/direction, cancel on
  release/reversal, soft limits, spine fault surfacing + `fault-reset` recovery, the 60 s combined
  manoeuvre, clean stop, the `fr3_droid` regression, and finalising this section) are **BLOCKED**,
  not failed — no code defect was found in `franka-vr`, `franka-robot`, `franka-spine`, or the
  coordinator/mux stack. Re-run recipe: bring the sim up fresh (budget up to ~90 minutes for a cold
  compile per the Known limitations note above, ideally after the host has cooled down), then
  resume at brief Step 6 (`./scripts/engage.sh` then jog the lift) — Steps 1-5 do not need
  repeating unless the sim itself changed. The substitute lift driver used for Step 5
  (`lift_jog.py` copied verbatim from `services/input/franka-vr/src/franka_vr/lift_jog.py` plus a
  small rclpy harness mirroring `vr_teleop_node.py`'s `_tick_lift`/`_send_lift_goal` exactly) is not
  part of this repo; it lived only in the gate implementer's scratch directory and would need to be
  recreated (or a physical Quest used instead) to continue Steps 6-10.

- **Live-sim end-to-end operator-UI gate, 2026-08-06 — PARTIAL: all steps PASSED
  except the induced-arm-fault-and-recovery step, which FAILED on a real defect**
  (Task 17). The sim was already up in `--mobile-duo --spine` mode with the full
  stack running (`data-collection-mobile`, `data-collection-ui-mobile`,
  `data-recorder-mobile`, `postgres-mobile` all `Up`, `migrate-mobile` applied its
  migrations successfully — see Known limitations note below on why it stays `Up`
  instead of exiting) and a physical Quest connected (a live operator was
  headset-testing throughout this gate; `franka-vr-mobile` ran normally the whole
  time, `base module enabled` / `lift module enabled` both logged, not
  restart-looping — the PENDING-HUMAN precedent from Tasks 11/13/20/23 did not apply
  this run). Detail per step:
  - **Registry + aggregation** — PASSED. `GET /api/v1/platform` returned
    `arms: {left, right}`, non-null `spine`/`base`, `inference_enabled: false`.
  - **Type contract** — PASSED. Regenerated `types.d.ts` via
    `docker exec data-collection-ui-mobile npx openapi-typescript
    http://localhost:3011/openapi.json -o /workspace/app/api/data-collection/types.d.ts`
    and diffed against `app/api/data-collection/platform.ts`: every field name and
    every `| null` union matches for `ArmStatus`, `SpineStatus`, `BaseStatus`,
    `PlatformStatus`. The generator additionally marks fields backed by a Pydantic
    default (e.g. `mux_status`, `error`, `position_mm`) as TS-optional (`?`); this is
    a cosmetic artifact of the generator reading "has a default" as "may be
    omitted," not a real wire difference — the live `/api/v1/platform` payload
    always includes every field. The prior checked-in `types.d.ts` was stale (built
    against an inference-focused backend); the regenerated one correctly has no
    `Inference*` schemas or `/api/v1/inference/*` paths, corroborating the negative
    check below. **Superseded — do not repeat this command.** Regenerating from *this*
    deployment's backend is what broke `npm run typecheck` for the whole shared UI
    codebase: `fr3_droid`'s `app/routes/inference/*` needs those very paths. The
    canonical regeneration runs against the `fr3_droid` config (the schema superset);
    see "Regenerating API Types" in the data-collection-ui README.
  - **Engage all** — PASSED. Both arms reached `FOLLOWING` with `mux_source: vr`;
    `ros2 topic echo --once /left/controller_coordinator/state` independently
    confirmed `data: FOLLOWING`. A repeat `Engage All` returned `already_engaged` for
    both arms with zero `Trigger`/state-change log lines after the two `[POST]
    .../engage` lines (confirmed via `docker logs --since`).
  - **Induced arm fault + recovery — FAILED (real defect, not fixed per this task's
    verification-only scope).** Stopping `control-source-mux-left` while the left
    arm was `FOLLOWING` correctly latched a `FAULT_HOLD` in the underlying
    `left_joint_follower_controller` (`Target watchdog fault (target joint states
    stale)`), which the coordinator surfaces as an automatic `FOLLOWING -> READY`
    (by design — `FAULT_HOLD` is not itself a coordinator state, per
    `controller_coordinator.hpp`). Calling `POST /api/v1/arms/left/fault-reset`
    then crashed the whole `ros2_control_node` process inside `franka-robot-mobile`
    (`exit code -13`, i.e. `SIGPIPE`) during the `get_ready` step's controller
    switch, with no auto-respawn — killing **both** arms' control and the base
    (`TmrHardware` shares the same node), not just the left arm being reset. This
    violates the gate's explicit "the other arm's card must be unaffected
    throughout" requirement and the "steps must list ... all `ok: true`" requirement
    (`get_ready` reported `ok: false`, `"Failed to transition to READY state"`).
    Recovery required restarting the `franka-robot-mobile` container (the one
    restart this gate run's operating constraints permitted); both arms were then
    re-engaged cleanly with the full 5-step sequence. **This is a FINDING for
    follow-up, not addressed here**: `fault_reset_arm`'s `get_ready` step is not
    safe to call while the shared `ros2_control_node` is mid-recovery from a
    watchdog `FAULT_HOLD` on this rig; needs its own root-cause task before this gate
    item can re-run clean.
  - **Spine** — PASSED (outcome 1, ROS reachable). `curl -sk
    https://127.0.0.10:8443/spine/api/state` → `"SwitchedOn"`; `.../position-mm` →
    `{"position": 277}`; `GET /api/v1/platform`'s `spine` block matched exactly
    (`state: SwitchedOn`, `position_mm: 277.0`, `ros_reachable: true`) — the
    2026-08-06 split-brain outcome (`ROS unreachable`) did not occur this run.
  - **Zero-camera COLLECT cycle** — PASSED. Two episodes were recorded via the
    backend API directly (`POST /api/v1/recording/start|stop|save`) in `TELEOP`
    mode: both reached `status: SAVED`, `processed: DEFAULT`, `shipped: DEFAULT`
    (no forever-`PROCESSING` hang, confirming the no-data-processor path is
    camera-less-safe) with non-empty MCAPs under
    `${DATA_ROOT}/raw_episodes/<date>/<id>/mcap/`. `ros2 bag info` on the second
    episode (chosen because it also exercises the gripper channel — see below) shows
    both arms' `measured_joint_states` (27488 / 27484 msgs),
    `/swerve_drive_controller/odom` (1374 msgs), and both grippers'
    `target_gripper_width_percent` (1 / 401 msgs) all `> 0`; the spine action-status
    topic had 1 message (no lift jog happened during the window, per the brief's
    explicit allowance). `GET /api/v1/devices` returned zero `CAMERA`-type devices,
    so the UI's camera-pane render loop is structurally empty — no broken tiles is a
    code-path guarantee here, not just an observation. Note: the first episode's
    left-gripper channel recorded 0 messages (nobody squeezed that controller's
    trigger in that 15 s window — it is an event-driven command topic, not a
    periodic state topic); the second episode's synthetic `ros2 topic pub --once`
    to both grippers' target-width topics confirmed the channel itself records
    correctly once a grip event fires.
  - **Negative checks** — PASSED. `GET /api/v1/inference/status` on
    `data-collection-mobile` → `404`. No `episode-viz-mobile` container and nothing
    listening on `4110` (Replay is a known-unavailable affordance on this rig, per
    Task 14/15 — not a defect). The *fr3_droid* backend on port `3001` was not
    running during this gate, so its `spine/switch-on` 404 check is **not
    applicable** this run (brief allows this: "if it is running").
  - UI reachable at `http://localhost:4001` (`302` to `/collect`, final `200`).
  Re-run recipe: with the sim and stack already up, re-run only the fault-reset
  step (engage both arms, stop `control-source-mux-left` while `FOLLOWING`, restart
  it, call `POST /api/v1/arms/left/fault-reset`) after the underlying
  `ros2_control_node` SIGPIPE is root-caused and fixed; every other step in this
  entry does not need repeating unless the sim itself changed.
