# fr3_mobile_duo

Quest 3 teleop of the Franka mobile platform: TMR omnidirectional base, spine lift, two FR3v2
arms with Robotiq grippers. **One** `controller_manager` drives all three `ros2_control`
hardware components over the upstream combined `mobile_fr3_duo` URDF.

`fr3_droid` is a separate stack on `ROS_DOMAIN_ID=58` with its own images; this one uses **59**.
Never run both at once on the same host.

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

## Topic map

Completed incrementally during sim validation: base rows in Task 11 Step 12, arm rows in Task 13
Step 9, mux/gripper/coordinator rows in Task 20 Step 12, lift rows in Task 24 Step 13. The
architectural summary lives in `docs/ARCHITECTURE.md` §2.8.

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

`R = Rz(yaw) @ Ry(pitch) @ Rx(roll)` (URDF `<origin rpy>` convention); `Rᵀ` is applied to the
VRPolicy action's linear `[0:3]` and angular `[3:6]` parts, after `rmat_reorder` and before IK
(`franka_vr.arm_pipeline.apply_base_rotation`). `rmat_reorder` stays the global VR-convention value
`[-3, -1, 2, 4]` for both arms — the ~-10° pitch shared by both arms proves the mount rotation is a
general rotation, which a signed permutation cannot express. Hardware validation in Task 25 Stage 4
refines these numbers only if they prove wrong; re-read `kinematics.yaml` rather than guessing if
the description commit ever moves.

**No values were re-tuned during the Task 20 phase-2 gate.** Steps 6-8, 10 and 11 of that gate
(per-arm grip engage, motion direction, single-arm parity, base gate, drive-while-engaged) all need a
physical Quest and could not run — `franka-vr-mobile` exits with `Device not found` and restart-loops
without one, exactly as Tasks 11/13 recorded. `rmat_reorder` and `base_rotation_rpy` therefore still
hold their shipped, description-derived values above; they are confirmed only by construction, not by
observed motion. This is a **PENDING-HUMAN** item for Task 25 Stage 4.

## Known limitations (robot-day)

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
