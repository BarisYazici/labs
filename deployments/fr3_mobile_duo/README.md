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

To stand down without tearing the stack down:

```bash
docker exec -i franka-robot-mobile bash -lc \
  'source /opt/ros/jazzy/setup.bash && source /workspace/src/install/setup.bash && \
   for a in left right; do ros2 param set /$a/control_source_mux active_source idle; \
                           ros2 service call /$a/controller_coordinator/stop std_srvs/srv/Trigger {}; done'
```

Both muxes keep streaming measured HOLD, so the follower controllers never see a stale
target — the arms hold position instead of faulting.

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

## Known limitations (robot-day)

- **Collision thresholds are unverified in sim.** `libfranka-sim`'s `SetCollisionBehavior` handler
  (`franka_sim_server.py` ~688-712) parses and ACKs the per-arm `SetFullCollisionBehavior` call
  the launch file makes at bring-up, but does not enforce the thresholds against anything in the
  physics step — the sim will accept and report success for any values without actually reacting
  to a simulated collision. Collision-threshold behavior (FCI reflex stops, error codes) remains
  unverified until tested on real hardware.
