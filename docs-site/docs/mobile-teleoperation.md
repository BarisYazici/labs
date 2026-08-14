# Mobile duo teleoperation

This page is the operator "how to drive it" reference for `fr3_mobile_duo`: the TMR
omnidirectional base, the spine lift, and the two FR3v2 arms, all driven from one Quest 3
headset. For bring-up (configuring `.env`, building images, the Operator UI panels) see
[Run the mobile duo station](fr3-mobile-duo.md) — this page assumes the station is already up and
focuses on the stick mapping, the lift's quirks, collision avoidance, and fault recovery you'll
actually use on a robot day. The deployment's own
[`deployments/fr3_mobile_duo/README.md`](https://github.com/BarisYazici/fr3-droid/blob/main/deployments/fr3_mobile_duo/README.md)
has the full architectural detail behind everything summarized here.

!!! danger "Never run `fr3_droid` at the same time"
    Both stacks are `network_mode: host` and would fight over the same Quest adb stream, the same
    Robotiq serial devices, and the same real-time CPU cores. Stop one before starting the other.

## Prerequisites

Everything in [Prerequisites](prerequisites.md) and [Hardware Setup](hardware-setup.md) applies.
On top of that, `fr3_mobile_duo` needs:

- `deployments/fr3_mobile_duo/.env`, copied from `.env.example`, with at minimum:

    | Variable | What it sets |
    |---|---|
    | `FR3_BASE_IP` | TMR base bridge address (`172.16.0.X` on a real rig; a `127.0.0.x` loopback bridge in sim) |
    | `FR3_LEFT_IP` | Left FR3v2 arm controller address |
    | `FR3_RIGHT_IP` | Right FR3v2 arm controller address |
    | `SPINE_IP` | Spine REST API address (on a real rig this is usually the same host as the base) |
    | `FRANKA_ROBOT_CONFIG` | `config_franka_robot.yml` (full station) or `config_franka_robot_base_only.yml` (base-only phase 1) |
    | `FR3_RT_CPUSET` / `FR3_NON_RT_CPUSET` | Optional CPU pinning — leave unset unless you're chasing the UI-lag symptom below |

    !!! warning "The robot IPs also live in the robot config"
        `.env` alone isn't enough: the same three addresses have to be set in the `robot_ip`
        fields of `config_franka_robot.yml` (`BASE`, `LEFT`, `RIGHT`) too. An arm that "won't
        connect" is often an address updated in one file but not the other.

- **Both FR3 arms unlocked with FCI enabled** in Franka Desk — see
  [Connect the robot](connect-robot.md).
- A Quest headset with **both controllers tracked and awake** — see
  [Connect the VR headset](connect-vr-headset.md). This station uses both sticks and both grips,
  so a controller that's gone to sleep silently removes an entire input axis.

## Starting the stack

```bash
cd deployments/fr3_mobile_duo
sudo ../common/host_rt_tune.sh   # required — start refuses without it
task mobile-duo:build            # first run, and after dependency changes
task mobile-duo:start            # or: task mobile-duo:start-base for phase 1
task mobile-duo:engage           # arms -> FOLLOWING, muxes -> vr
```

`task mobile-duo:start` brings up `franka-robot-mobile`, `franka-vr-mobile`, `franka-spine`, both
muxes/coordinators, both gripper clients, **and** the operator-UI stack in one call. Open the UI at
<http://localhost:4001>.

Switch the spine on from the Platform panel's **Spine** card (**Switch-On**) before jogging the
lift — or headlessly:

```bash
curl -X POST http://localhost:3011/api/v1/spine/switch-on
```

!!! tip "What healthy looks like"
    In `task mobile-duo:logs SERVICE=franka-robot`, a good bring-up shows one connection line per
    hardware component — three in total, one each for the base, left arm, and right arm — followed
    by `Cartesian velocity rate limiting is ACTIVE: translational v/a/j = ... rotational v/a/j = ...`
    for each arm. If you see fewer than three connection lines, one endpoint wasn't reachable when
    the container started — see [Troubleshooting](#troubleshooting) below.

!!! warning "Bring the sim up before the stack, if you're on sim"
    Against `libfranka-sim`, starting `franka-robot-mobile` before the sim's three FCI bridges
    (`left`, `right`, `base`) are listening looks like an engage failure from inside the UI, but the
    real cause is upstream: the hardware components never got a working connection, so
    `controller_manager` has nothing for the follower controllers to claim. Wait for all three
    bridges in the sim's own log first.

## Control mapping (drone style)

Once both arms are `FOLLOWING` (mux source `vr`), the whole platform is driven from one headset:

| Input | Effect |
|---|---|
| Left grip | Engage the left arm |
| Right grip | Engage the right arm |
| Left trigger / right trigger | Left / right Robotiq gripper width |
| Right stick Y | Base `vx` — forward / back |
| Right stick X | Base `vy` — strafe (stick right ⇒ base right) |
| Left stick X | Base `wz` — yaw (stick right ⇒ turn right) |
| Left stick Y | Spine lift jog (stick up ⇒ spine up) |

!!! note "The lift only moves from the headset"
    The Spine card's height readout in the UI is display-only. The left stick is the only jog
    control, and it's gated on an arm being in an operating state — jogging does nothing until at
    least one arm has been engaged.

## Driving the lift

The spine's firmware motion API is **blocking with no halt**: once a jog goal is sent, the lift
runs the whole way to that target — there is no way to stop it mid-travel short of a fault. Keep
this in mind before committing to a large jog:

- A move you start always completes, even if you release the stick immediately after.
- The Quest-side goal has its own timeout, and a lift move longer than about **15 seconds** outlives
  it — the jog module gives up waiting on that particular goal well before the physical lift
  finishes moving. The lift keeps moving regardless; only the *tracking* of that specific goal times
  out.
- Because of both of the above, jog in short taps rather than holding the stick over for a large
  travel, especially near the top or bottom of the 0–0.85 m range.

## Collision avoidance

Unlike the single-arm `fr3_droid` station, the followers here don't guard an axis-aligned cartesian
workspace box — on this carriage each arm base sits at a steep, non-axis-aligned mount angle, so a
box guards neither hazard that actually exists. Instead each follower runs a **capsule-based**
repulsion field against the other arm and against the spine column (evaluated with the same
nine-capsule FR3 approximation `safe_gravity_compensation_controller` already uses). The push-back
is deliberately soft and bounded — a firm nudge, never an override — but because the column is
modelled over its *entire* travel range rather than its instantaneous height, expect a noticeable,
growing resistance when reaching back toward it or toward the other arm; that's expected geometry,
not a fault. Watch a follower's own `~/collision_state` topic (10 Hz, `min_gap=… active=…
max_tau=… cross_arm=on|off pairs=…`) if you want to see it quantitatively rather than just feel it.

If one arm is powered off or unreachable, bring the stack up with the cross-arm half disabled so
the healthy arm doesn't get blocked from activating (it would otherwise try to claim the dead arm's
state interfaces):

```bash
LAUNCH_ARGS="cross_arm_collision:=false" docker compose --profile robot up franka-robot
```

Confirm it took with `ros2 topic echo /left_joint_follower_controller/collision_state` —
`cross_arm=off`. The spine-column repeller and every other safety reflex stay active in this mode;
only arm-vs-arm avoidance is lost, which is fine because the hazard it guards doesn't exist with
one arm dead.

## Fault recovery

**Arms.** Use the arm's **Fault-Reset** button in the UI (or `task mobile-duo:fault-reset` for both
arms plus the spine), after releasing both Quest grips — the mux refuses to select the VR source
while a grip is held. On this station, fault-reset first re-activates the arm's `ros2_control`
hardware component (a libfranka reflex can deactivate it, after which every controller switch fails
with `command interface ... is not available` until something puts the component back), then runs
the normal stop → get_ready → start_operating cycle, then puts the mux back on `vr`.

**Base.** The base card has no fault-reset button — the base has no operator action beyond driving
it with the Quest. If just the base's `TmrHardware` component needs to be driven back to `active`,
run the same lifecycle transition the arm Fault-Reset button uses, but by hand:

```bash
docker exec -i franka-robot-mobile bash -lc \
  'source /opt/ros/jazzy/setup.bash && source /workspace/src/install/setup.bash && \
   ros2 control set_hardware_component_state TmrHardware active'
```

!!! warning "A SIGPIPE during arm fault-reset can take the base down too"
    All three hardware components share **one** `controller_manager` node. A known issue
    (unresolved — see the deployment README's Known limitations) can crash that whole node
    (`SIGPIPE`, exit `-13`) during an arm's `get_ready` step after a watchdog `FAULT_HOLD`, taking
    **both** arms and the base down together, not just the arm being reset. If the command above
    doesn't come back, or the base card goes stale right after an arm fault-reset, restart the
    whole container instead of chasing individual components:

    ```bash
    docker restart franka-robot-mobile
    ```

## Troubleshooting

### Operator UI feels laggy

**Cause:** host contention between the RT control loop and everything else on the box.

**Fix:** confirm `sudo ../common/host_rt_tune.sh` was applied, then set `FR3_RT_CPUSET` /
`FR3_NON_RT_CPUSET` in `.env` to pin the robot containers off the cores `host_rt_tune.sh` isolated
(e.g. `FR3_RT_CPUSET=6,7,14,15`, `FR3_NON_RT_CPUSET=0-5,8-13` on a 16-thread box tuned with
`isolcpus=6,7,14,15`) and restart the stack.

### Arm drops out with a communication/`communication_constraints_violation` error

**Cause:** all three hardware components run their `read()`/`write()` cycle asynchronously at
1 kHz. A scheduling hiccup of even 1–4 ms can turn into dropped FCI cycles, which trips libfranka's
communication-violation reflex. This deployment patches `manage_overruns=false` so a missed cycle
doesn't compound into more missed cycles, but it can't fix an underlying scheduling stall.

**Fix:** confirm host RT tuning is applied (see above), and if it recurs under load, pin
`FR3_RT_CPUSET` the same as for the laggy-UI symptom.

### The lift isn't moving

**Cause:** either no arm is in an operating state yet (the lift jog gate requires it), or
`franka-spine` itself isn't happy.

**Fix:** confirm at least one arm is `FOLLOWING`, then check the spine node's own logs:

```bash
task mobile-duo:logs SERVICE=franka-spine
```

If the Spine card in the UI reads **"ROS unreachable"**, check the REST endpoint directly before
concluding the spine is down — its ROS services can hang while the REST API keeps answering:

```bash
curl -k https://<spine-ip>/spine/api/state
```

A valid response there while the card still says unreachable is the known ROS/REST split-brain
case, not a contradiction.

!!! tip
    `task mobile-duo:logs SERVICE=<name>` is the first thing to reach for on any symptom not
    covered above. The general [Troubleshooting](troubleshooting.md) page covers FCI/Desk/headset
    issues common to both stations.

---

Next: [Run the mobile duo station](fr3-mobile-duo.md){ .md-button }
