# Run policy inference

`franka-policy` is a remote learned-policy source. It and `franka-vr` run
together on separate source topics; `control-source-mux` grants one source
exclusive hardware-target ownership at runtime.

## Starting the inference stack

Bring the station up with the `policy` profile included:

```bash
task start-droid-inference   # alias: task droid-inference
```

This is the same bring-up as `task start-droid` (see
[Start teleoperation](start-teleop.md)) plus the `policy` profile.

Before starting, point `franka-policy` at the remote GPU policy server in
`deployments/fr3_droid/.env`:

```bash title="deployments/fr3_droid/.env"
GPU_INFER_ENDPOINT=ws://<gpu-host>:8765
```

The connection is a WebSocket carrying msgpack-encoded messages to the remote
GPU server. The node fails closed on any endpoint or contract mismatch — see
[Supported checkpoint contracts](#supported-checkpoint-contracts) below.

With the stack up, open the web UI at <http://localhost:4000> and go to the
**INFERENCE** page: pick a target workstation, enter the task, and press
**Start inference**. The backend switches the control mux to `policy`, drives
the arm to `FOLLOWING` automatically (`ensure_operating`), and calls the
`start_policy` service. The status line on the page reflects whether the
policy server is currently reachable.

## Supported checkpoint contracts

Production supports exactly two named contracts:

| Contract | 10D state and action layout | Pose frame | Z offset | State gripper | Action gripper |
|---|---|---|---:|---|---|
| `droid_ft5` | `[x, y, z, rot6d(6), gripper]` | DROID Panda-hand-compatible FK `wrist_tcp_site` | +0.01 m | normalized `closed01` | normalized `closed01` |
| `fr3_station_rot6d10` | `[x, y, z, rot6d(6), gripper]` | recorded measured Robotiq TCP (`o_t_ee`) | 0 m | raw knuckle radians | normalized `closed01` |

`closed01` means 0=open and 1=closed. The FR3 Station action is transformed
from measured `o_t_ee` into `wrist_tcp_site` before wrist-TCP IK. Although both
contracts have the same 10D shape, their Cartesian frame and state gripper
semantics differ. They are not interchangeable, and dimensions alone cannot
identify a model.

Euler models, FR3 20D models, and FR3 models with normalized state grippers are
unsupported. Do not select, rename, or infer a contract for any of those
variants.

## Start safely

Set `profile` in `deployments/fr3_droid/config_policy.yml`, then start the
GPU server with the matching required `--contract-name`:

```bash
python franka_policy_server.py \
  --ckpt /path/to/pretrained_model \
  --contract-name fr3_station_rot6d10
```

Before `start_policy` enables inference, the robot-side node requests server
metadata. The server `contract_name`, `state_dim`, and `action_dim` must match
the configured profile exactly. A missing or mismatched metadata response keeps
inference disengaged. The mux continuously publishes measured-joint HOLD while
policy is inactive or degraded. If the mux stream itself becomes stale, the
live follower controller latches `FAULT_HOLD`; it does not shut down.

Successful robot-state and gripper callbacks are timestamped with a local
monotonic clock and each must remain within its positive 0.5-second freshness
limit. Malformed, non-finite, conversion-failed, or stale feedback invalidates
actions. The timer continues last-known finite measured-q HOLD; it never
fabricates a target before the first finite state.

`gripper_invert` is a separate hardware/rig setting. It maps the normalized
action gripper to this station's Robotiq width-percent command and does not
change checkpoint semantics.

!!! info "Replay stays available"
    `episode-viz` is always running in `fr3_droid`. Policy mode disables new
    recordings, but existing episodes remain available for
    [replay](review-recorded-episodes.md).

## Validation status

- offline: passed 2026-07-17 — full baked-image suite, 178 tests, including
  deterministic invalid/stale HOLD and recovery coverage for both output modes
- no-motion: passed 2026-07-17 — both explicit contracts plus stopped policy,
  metadata mismatch, and malformed action passed the localhost-only synthetic
  ROS harness, including a continuous measured-joint HOLD stream beyond 0.5
  seconds in each of those three HOLD scenarios
- gripper-only: not run
- arm-motion: not run

The no-motion phase started no robot driver, coordinator, Robotiq driver,
follower controller, or other hardware-facing deployment.
