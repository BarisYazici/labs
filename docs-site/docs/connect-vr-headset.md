# Connect the VR headset

!!! info "Headset hardware setup lives in the DROID guide"
    Pairing a Meta Quest for teleop — enabling **Developer Mode**, turning on **USB debugging**,
    installing `adb`, and pairing the hand controllers — is **not** LABS-specific. It's covered in
    full by the DROID project's software-setup guide:

    [DROID software setup guide :octicons-link-external-16:](https://droid-dataset.github.io/droid/docs/software-setup)

    LABS reuses the same Oculus/Quest teleop lineage (`oculus_reader` + `droid.controllers.VRPolicy`),
    so complete that guide first. The rest of this page only covers what's specific to the LABS
    `fr3_droid` deployment.

## Connection mode: USB or Wi-Fi adb

The `franka-vr` container talks to the headset over `adb`, either through a USB cable or over Wi-Fi.

=== "USB"

    Plug the Quest into the host machine over USB and accept the debugging prompt on the headset (from
    the DROID guide above). No `.env` changes are needed — USB is the default when
    `OCULUS_READER_IP` is unset.

=== "Wi-Fi"

    Set the headset's IP address in `deployments/fr3_droid/.env` (commented out in
    `.env.example`):

    ```bash title="deployments/fr3_droid/.env"
    OCULUS_READER_IP=192.168.x.x
    ```

    The headset and host must already be paired over `adb` at that IP (see the DROID guide) before
    starting the stack.

## First run: companion app

The `oculus_reader` component (vendored at `services/input/franka-vr/src/third_party/oculus_reader`)
provides the companion app the headset uses for teleop; follow its README / the DROID guide if the
app isn't already installed. Either way, make sure the headset is reachable over `adb` (USB or Wi-Fi)
before the `franka-vr` container starts.

## Why the container needs deep device access

The `franka-vr` service (`services/input/franka-vr/docker-compose.yml`) runs with:

- `network_mode: host` — ROS 2 / Zenoh traffic plus Quest `adb` reachability.
- `privileged: true` — USB/adb access to the headset.
- `/dev:/dev` — the Quest's USB device nodes passed straight through.

On startup, the node also disables the Quest's proximity-based auto-sleep: it sends two
`adb shell am broadcast` calls (`com.oculus.vrpowermanager.automation_disable` and
`.prox_close`) so the headset doesn't pause the (immersive, `vr_only`) teleop app the instant it
detects it isn't being worn — see `disable_quest_proximity()` in
`services/input/franka-vr/src/franka_vr/vr_teleop_node.py`. This lets the headset sit on a stand
facing the workspace without the pose stream dying. It's best-effort and device-level: safe no-op
if `adb` is missing/unauthorized, and it only needs re-sending once per Quest reboot (which the
node does automatically on every run).

## Teleop mapping config

Tracker-to-robot mapping, control rate, and gripper direction live in
`deployments/fr3_droid/config_vr.yml` — there's no IP address or pairing state in this file,
just teleop ergonomics:

```yaml title="deployments/fr3_droid/config_vr.yml"
franka_vr:
  ros__parameters:
    namespace: fr3
    control_hz: 15.0
    stock_mapping: false   # true = DROID-dataset-faithful mapping
    gripper_invert: true   # push right trigger -> gripper CLOSE
```

## Engaging teleop

Once the stack is up (next page), you start following the headset by squeezing the **grip
trigger** on the right controller — releasing it holds the arm in place without dropping the
control stream. The full engage/record/disengage flow is covered on the next page.

!!! warning "Keep the headset still and aimed at the workspace when engaging"
    The pose captured at the moment you squeeze the grip trigger becomes the teleop origin. If the
    headset is drifting, tilted away from the workspace, or was just picked up, that bad pose gets
    baked in as the reference frame and teleop motion will feel offset or rotated. Aim the headset
    at the workspace and hold it steady for a moment before gripping to engage.

## Navigating the UI from the headset

The **right** thumbstick can drive focus around the Collect page's buttons without taking the
headset off: deflecting the stick past a 0.65 deadzone emits a discrete left/right/up/down event,
and holding it past the deadzone key-repeats in that direction. Pressing the **A** button
activates whichever control currently has focus. This lets you run the whole record/review
workflow — start teleoperation, engage the arm, start/stop recording, discard or save an episode —
without leaving the headset.

Events are published by the `franka-vr` node as `std_msgs/String` messages on
`/fr3/leader/vr/ui_event`, and the web UI long-polls them from the backend at
`/api/v1/vr/ui-events`.

The feature is gated by `ui_navigation_enabled` in `config_vr.yml`. When it's disabled, the
legacy A/B save/discard button mapping applies instead.

!!! note
    The **left** thumbstick is currently unused by this feature. UI navigation only moves focus
    and activates page controls — it never touches arm or gripper control.

---

Next: [Start teleoperation](start-teleop.md){ .md-button }
