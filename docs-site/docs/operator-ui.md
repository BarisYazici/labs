# Operator UI Guide

The web UI lives at <http://localhost:4000>, backed by the `data-collection` API at
`http://localhost:3001` (Swagger docs at `/docs`), the `data-recorder` service at `:3002`, and the
`episode-viz` replay viewer at `:4100`. It has three pages — **COLLECT DATA**, **EPISODES**, and
**INFERENCE** — plus a header **CONTROL MODE** badge (`Idle` / `Teleop` / `Inference`) that shows
which source currently owns the arm through the control-source mux.

## Collect page

![Collect page tour](assets/ui-collect-annotated.svg)

The Collect page centers on the **Record Episode** card, alongside a **System Status** panel
(Teleoperation / Cameras / Robots) and live camera tiles for the exterior and wrist views. Pick a
task from the **Task** selector before you start — it's saved with the episode.

Recording follows a three-button state machine:

```text
IDLE --"Start teleoperation"--> READY --"Engage arm"--> SYNCING --> FOLLOWING
  --"Start recording"--> RECORDING --"Stop recording"--> REVIEWING
  --(Discard / Save as failed / Save as successful)--> IDLE
```

Keyboard shortcuts `a` / `b` / `c` map to the three primary buttons, which also makes the page
foot-pedal friendly. You can also drive this whole flow from the headset — see
[Navigating the UI from the headset](connect-vr-headset.md#navigating-the-ui-from-the-headset).
**Gravity comp** and **Recover** are available at any point in the flow.

### What happens behind the buttons

![Behind the buttons](assets/teleop-inference-flow.svg)

- **Start teleoperation** — the UI sends `POST /api/v1/teleop/start`. `control-source-mux` switches
  from `idle` to `vr` (refused while the VR grip is already engaged), and the controller
  coordinator activates `safe_gravity_compensation_controller` — the page moves to `READY`.
- **Engage arm** — the coordinator switches to `joint_follower_controller`; the state moves through
  `SYNCING` to `FOLLOWING`, at which point the arm mirrors the VR controller pose.
- **Start recording** — `ros2 bag` records the configured topics (robot state, wrenches, gripper
  state, VR poses, and the three H.264 camera streams) to an MCAP under
  `data/raw_episodes/<yyyy>/<mm>/<dd>/<episode_id>/`.

Every mux switch enforces hold ticks and requires fresh arm samples, so a stale or degraded source
can't silently take over — see [Run policy inference](run-policy-inference.md) for the watchdog
behavior on the policy side of the same mux.

## Episodes page

Lists saved episodes with their `successful` / `failed` label, and a detail pane with episode
metadata. **Show replay** lazy-loads the embedded Rerun 0.34.1 viewer; `episode-viz` converts the
MCAP to a `.rrd` on first open, so the first load takes a few seconds while later opens hit the
bounded cache. Camera video is passed through as H.264 without re-encoding, and the robot is
rendered via forward kinematics from the URDF. **Open in new tab** gives the same viewer a full
browser window. See [Review recorded episodes](review-recorded-episodes.md) for cache limits,
raw-vs-processed fallback, and service-health checks.

## Inference page

Pick a target workstation, enter the task, and use **Start inference** / **Stop inference**; a
reachability dot shows whether the configured policy server currently responds. See
[Run policy inference](run-policy-inference.md) for the checkpoint contracts, the
`GPU_INFER_ENDPOINT` setting, and how to bring the stack up with `task start-droid-inference`.
