# THROWAWAY SPIKE: ZED stereo -> Meta Quest 3

This directory is a **throwaway feasibility probe**, not production code. It answers one
question: can the ZED stereo pair be viewed in stereo on a Quest 3 without building a new
native APK?

It deliberately does **not** touch the `data-collection` service, the station config, or the
`fr3_mobile_duo` deployment. It runs as its own container on its own port so it cannot
collide with the mono `/collect` preview work happening in `../labs-zed-viewer`.

## Why WebXR instead of an APK

The Quest app in this repo (`com.rail.oculus.teleop`) is a **prebuilt binary only** — no
source, no Gradle project, no build pipeline. It cannot be extended to render video.
WebXR in the Oculus Browser needs no APK at all.

## Why `adb reverse`

WebXR refuses to start an `immersive-vr` session on an insecure origin. Browsing to
`http://<lan-ip>:4100` from the headset shows the page but cannot enter VR. `adb reverse`
makes the server appear to the headset as `http://localhost:4100`, which is a trusted
origin, so no TLS certificate is needed.

## Run

```bash
./run.sh
```

Then in the headset: open Oculus Browser, go to `http://localhost:4100`, confirm the
side-by-side 2D preview is live, then press **Enter VR**.

## Result: feasible, verified on hardware

Measured on a Quest 3 (OculusBrowser 149 / Chromium 149) against the ZED on ROS domain 34:

| Check | Result |
|---|---|
| `isSecureContext` on `http://localhost:4100` via `adb reverse` | `true` — no TLS needed |
| `navigator.xr.isSessionSupported('immersive-vr')` | `true` |
| Immersive session | starts and sustains **90 fps** |
| View mapping | view 0 = `left`, view 1 = `right` |
| Per-eye stream on-headset | 1280x720, ~16 Hz, ~165 KB/frame |
| Stereo pair bandwidth | ~44 Mbit/s total |

`evidence-quest-framebuffer.png` is an `adb exec-out screencap` of the headset's stereo
framebuffer showing the live feed in both eyes with real parallax.

## The stereo felt unfusable at first: root cause

The first version drew the image into raw NDC, which assumes each eye's frustum is symmetric
and centred. On a Quest 3 it is neither. Measured from the live session:

```
left eye:   frustum left=-54.00  right=+40.00 deg
right eye:  frustum left=-40.00  right=+54.00 deg
=> NDC x=0 points at -7.00 deg (left eye) vs +7.00 deg (right eye)
=> 14.00 deg of spurious divergent offset
```

Comfortable fusion tolerates roughly 1-2 degrees, so 14 degrees of divergence is unfusable —
the eyes are handed two images pulled apart far beyond what the brain can merge. On top of
that, fitting the 82.3 deg camera image to the full 94 deg viewport stretched it by ~1.14x.

Both defects had the same cause: bypassing `view.projectionMatrix`. The fix renders the video
as a quad in each eye's own view space through that eye's projection matrix, sized from the
ZED's real intrinsics (served at `/intrinsics`), and applies no eye translation so the quad
adds no parallax of its own and the only disparity is the one baked into the pixels.

`verify_alignment.py` asserts the result, and is the regression check for this bug:

```
left  centre=+0.000 deg  edges=[-40.38, +41.96]  hfov=82.34 deg
right centre=+0.000 deg  edges=[-40.38, +41.96]  hfov=82.34 deg
divergence between eyes: 0.0000 deg
PASS: both eyes agree and the image subtends the camera's own field of view
```

Ruled out by measurement before touching the renderer, via `diag_geometry.py`:

- baseline is 62.9 mm, essentially human IPD, so this was never hyperstereo
- vertical misalignment is 0.17 px (0.02% of height), so rectification was fine
- the global shift sign is negative, so the eyes were never swapped

## Why the stream is 15 Hz, not 30

The bottleneck is the ZED wrapper on the robot PC, not this pipeline. From the node's own
diagnostics (`diag_geometry.py` neighbours; see `/diagnostics` on domain 34):

```
Camera model:      ZED-M (ZED Mini), S/N 18266722
Camera Grab rate:  30 Hz
Data Capture:      Mean Frequency: 30.1 Hz (100.4%)     <- capture is healthy
Video/Depth:       Mean Frequency: 15.5 Hz (51.7%)      <- publishing is not
Video/Depth:       Processing Time: 0.0324 s (Max 0.033) <- 32-37 ms vs a 33.3 ms budget
```

The publish stage costs slightly *more* than one frame period, so it misses every deadline and
can only publish on every second grab. Because publishing is quantised to the 30 Hz grab grid,
the achievable rates are 30, 15, 10 — it cannot do 30, so it falls to 15. It is only 5-10%
over budget, so a modest reduction in per-frame work should recover the full 30 Hz.

Falsified by measurement, one variable at a time (`diag_rate.py`):

| hypothesis | test | result |
|---|---|---|
| subscriber queue too shallow | depth 1 vs 10 | no change (15.3 vs 15.4 Hz) |
| DDS receive buffer too small | +10 MB `SocketReceiveBufferSize` | no change (15.3 Hz) |
| per-process subscriber ceiling | one eye alone; two separate processes | no change (15.1-15.5 Hz) |
| single-threaded executor | `MultiThreadedExecutor` | no change (15.1 Hz) |
| JPEG encode cost | sweep `jpeg_quality` 95 -> 60 | no change; frame stayed ~172 KB, so the parameter is accepted but never applied |

Also ruled out: the network. The ZED arrives over the wired gigabit link at well under
capacity, and the ~10 MB/s seen on `enp0s31f6` is shared with the Franka arms' 1 kHz state
traffic, so interface totals must not be attributed to the camera.

### Confirmed cause: ~15 ms of JPEG encode per subscribed eye

Measured by varying only the number of subscribed compressed streams, with the ZED node
otherwise untouched:

| subscribed compressed streams | wrapper elaboration | wrapper rate | delivered |
|---|---|---|---|
| one eye | 18.0 ms | 26.5 Hz (88%) | 27.2 Hz |
| both eyes | 33.0 ms | 16.4 Hz (55%) | 16.4 Hz |

Each 1280x720 JPEG stream costs the wrapper about 15 ms. One eye fits inside the 33.3 ms
budget; two land exactly on it and halve to every other grab. This is why `video.publish_rgb:
false` changed nothing — that stream had no subscribers, so it was never being encoded.

Note the trap: `jpeg_quality` is settable at runtime and reports success, but is only read when
the publisher is created, so runtime sweeps show no effect at all (frame size held at 172 KB
from quality 95 down to 60). It must be set before the node starts.

This wrapper version exposes only `format`, `jpeg_quality` and `png_level` per stream, plus
`general.grab_resolution` and `general.pub_resolution`. There is no `pub_downscale_factor`, and
`pub_resolution` is read-only, so resolution can only be reduced at the grab stage.

### Setting jpeg_quality: the YAML spelling that actually binds

The parameter name starts with a dot, because image_transport derives it from the topic by
stripping the first namespace segment and replacing `/` with `.`: for
`/zed/zed_node/left/color/rect/image` that yields `.zed_node.left.color.rect.image`.

Nesting cannot express a leading dot. Both of these were measured and do **not** bind (the
value reads back as 95):

```yaml
        left:                     # -> left.color.rect.image.jpeg_quality
        zed_node:                 # -> zed_node.left.color.rect.image.jpeg_quality
```

A flat quoted key does bind, because the parser joins *nested* keys with dots and does not
split dots inside a key, so the key is taken literally:

```yaml
/**:
    ros__parameters:
        '.zed_node.left.color.rect.image.jpeg_quality': 75
        '.zed_node.right.color.rect.image.jpeg_quality': 75
```

Verify with `ros2 service call /zed/zed_node/get_parameters ...`; it must read back 75.

Measured effect at 1280x720, both eyes subscribed:

| | quality 95 | quality 75 |
|---|---|---|
| frame size | 171 KB | 48 KB |
| pair bandwidth | 5.32 MB/s | 1.68 MB/s |
| wrapper elaboration | 33-38.6 ms | 30.4 ms |
| delivered per eye | 15.2 Hz | 17.3 Hz |

Worth keeping for the 3x bandwidth saving alone, but it does not reach 30 Hz. Per-eye encode
only fell from ~15 ms to ~13.7 ms, so the cost is dominated by fixed per-pixel work rather than
the compression ratio. At 30.4 ms against a 33.3 ms budget the mean fits but the jitter does
not, hence 59% of frames.

### Final configuration: HD720 at 30 Hz, ~27 Hz delivered

Unclamping the Jetson's CPU removed the need to trade resolution away. In `zedm.yaml`:

```yaml
        general:
            grab_resolution: 'HD720'
            grab_frame_rate: 30      # integer
            pub_frame_rate: 30.0     # double; override here or publishing stays capped
        '.zed_node.left.color.rect.image.jpeg_quality': 75
        '.zed_node.right.color.rect.image.jpeg_quality': 75
```

plus `sudo nvpmodel -m 0` (MAXN) on the Jetson.

| HD720, both eyes | at the start | final |
|---|---|---|
| delivered per eye | 15.2 Hz | **26.5 Hz** |
| wrapper elaboration | 33-38.6 ms | **20.4 ms** (budget 33.3) |
| wrapper rate | 15.0 Hz (50%) | **28.1 Hz (93.7%)** |
| frame size | 171 KB | 51 KB |
| pair bandwidth | 5.32 MB/s | 2.70 MB/s |
| headset render | 90 fps | 90 fps |

MAXN raises the cap but `schedutil` only reached ~1.73 of the 2.2 GHz available, since per-frame
encode is too bursty to demand more; that 15% clock gain produced a 16% elaboration gain, which
confirms the work is clock-bound. `sudo jetson_clocks` would pin the full 2.2 GHz if more margin
is ever needed.

The remaining ~3.5 Hz is not compute: `Data Capture` sits at 33.16 ms against a 33.33 ms budget,
so the capture stage is now the constraint and it is USB/SDK bound.

### Earlier fallback: VGA at 60 Hz grab, ~48 Hz delivered

Added to `zedm.yaml`:

```yaml
        general:
            grab_resolution: 'VGA'   # 672x376, was HD720
            grab_frame_rate: 60      # integer
            pub_frame_rate: 60.0     # double; lives in the common config, override it here
                                     # or publishing stays capped at 30 Hz
        '.zed_node.left.color.rect.image.jpeg_quality': 75
        '.zed_node.right.color.rect.image.jpeg_quality': 75
```

Result, end to end:

| | HD720 @ q95 | VGA/60 @ q75 |
|---|---|---|
| delivered per eye | 15.2 Hz | **46.9 Hz** |
| frame size | 171 KB | 17 KB |
| pair bandwidth | 5.32 MB/s | 1.58 MB/s |
| wrapper elaboration | 33-38.6 ms | 9.3 ms (budget 16.7 ms) |
| headset render | 90 fps | 90 fps |

The remaining limit is the **capture** stage, not publishing: `Data Capture` reports 59.7 Hz at
a `Tot. Processing Time` of 16.57 ms against a 16.67 ms budget, so the video stage gets 79.9%
of frames and lands at ~48 Hz. Publishing has ample headroom at 9.3 ms.

**Watch out when changing resolution:** VGA is not a downsample of HD720 — the field of view is
genuinely wider (85.45 deg vs 82.34 deg) and `fx` drops from 731.6 to 363.6. The viewer must
re-read `camera_info` or the 1:1 angular mapping silently goes ~4% wrong. `server.py` now tracks
intrinsics changes instead of caching the first message, and `verify_alignment.py` re-checks the
rendered field of view against the camera's own.

### What would actually raise it

Everything below is read-only at runtime and needs a change to the ZED launch config on the
robot PC plus a node restart:

- `video.publish_rgb` is `true`, publishing a third 1280x720 stream that duplicates the left
  eye and has no subscribers. Turning it off removes roughly a third of the stage's work,
  which should clear the 33.3 ms budget. Cheapest option, no loss of image quality:

  ```yaml
  video:
    publish_rgb: false        # drop the duplicate of the left eye
    publish_left_right: true  # must stay true: this is the stereo pair
  ```

  On the robot PC this lives in the wrapper's own params file, not in this repo — for
  zed-ros2-wrapper 5.x that is `zed_wrapper/config/common_stereo.yaml` (4.x: `common.yaml`),
  possibly overridden by `zedm.yaml` for this ZED-M. It can also be supplied without editing
  the wrapper via `ros_params_override_path:=<file>`. The node must be restarted; the
  parameter is read-only at runtime.

  Expect afterwards: `Video/Depth` at ~30 Hz (~100%), encode time falling from ~35 ms toward
  ~23 ms, and ~27-30 Hz delivered per eye. Note this doubles the stereo pair to roughly
  85 Mbit/s, which is comfortable on the wired link and over adb-via-USB, but is worth
  re-checking if the headset is ever moved to wireless adb.
- `general.pub_resolution` is `NATIVE` and `general.grab_resolution` is `HD720`. Downscaling
  either cuts the cost further, at the price of detail.
- If the robot PC has an NVIDIA GPU, the ffmpeg/H.264 transport moves encoding off the CPU.

Confirmed unhelpful: `general.pub_frame_rate` is already 30.0, and lowering it cannot help
because 15 Hz is a quantisation floor, not a throttle.

## The publisher: Jetson AGX Orin, CPU-throttled

The ZED-M is attached to a **Jetson AGX Orin Developer Kit** at 172.16.16.50, running
L4T 36.4 / JetPack 6. Domain 34 is shared by several developers, so the host was identified by
serial number rather than assumption: the camera attached there is S/N 18266722, which is what
the wrapper's own diagnostics report.

`diag_source.py` is not what established that. Sniffing RTPS only showed discovery chatter from
the `ros2` CLI daemon, because the publisher happened to be stopped at the time — visible in the
output as ~0 MB/s. A sniff is only meaningful while the stream is actually running, and
`ros2 topic info` reporting `Publisher count: 0` with a nonzero subscription count is the quick
way to notice a stopped publisher: the topic still appears in `ros2 topic list` purely because
subscribers keep it there.

Two levers, both on that machine:

- **The CPU is clamped well below the module's ceiling.** Power mode 3 (`MODE_50W`) caps the
  A78 cores at 1497600 kHz against a hardware maximum of 2201600 kHz, and one cluster sits
  pinned at the cap. `MAXN` (mode 0) is uncapped. Since JPEG encode is single-thread bound, a
  47% clock increase should take per-eye encode from ~13.7 ms to ~9.3 ms, which would fit two
  eyes of HD720 inside the 33.3 ms budget. `sudo nvpmodel -m 0`, revert with `-m 3`. Costs power
  and heat, which matters on a battery-powered mobile robot.
- **Hardware H.264 is available**, exposed via V4L2 on JetPack 6 as `/dev/v4l2-nvenc` with a
  working `nvv4l2h264enc` GStreamer element. Note the JetPack 5 path `/dev/nvhost-msenc` does
  **not** exist here, so checking for it gives a false negative. There is no `ffmpeg` on PATH
  and no `ffmpeg_image_transport` installed, and this repo's `encoder: 'libx264'` would be the
  wrong choice on ARM — a Jetson hardware encoder is needed.

## Shared ROS domain: subscribers cost the publisher

Domain 34 carries several developers' machines. Because the wrapper encodes **per subscribed
stream** at ~15 ms each, every additional subscriber to a compressed ZED topic eats the
publisher's frame budget and slows the camera for everyone, with no visible cause at either end.
Our own two-eye subscription is what originally took it from 27 Hz to 15 Hz. Worth considering a
dedicated `ROS_DOMAIN_ID` for the rig.

## Operational gotchas found the hard way

- **The teleop APK steals the immersive session.** `franka-vr` launches
  `com.rail.oculus.teleop` when its container starts, and while that app holds immersive
  focus the browser's `requestSession` fails with "The specified session configuration is not
  supported". Bring the browser back to the foreground with
  `adb shell am start -a android.intent.action.VIEW -d http://localhost:4100 com.oculus.browser`.
  Once the browser has been refused, it may keep refusing until it is restarted
  (`adb shell am force-stop com.oculus.browser`).
- **The first session after a page load renders one frame and stalls.** Ending it and
  re-entering gives a healthy 90 fps loop. `verify_alignment.py` retries around this.

## Actual ZED topic names

This wrapper does **not** publish `/zed/zed_node/rgb/image_rect_color`. The real topics are:

- `/zed/zed_node/{left,right,rgb}/color/rect/image` — `sensor_msgs/Image`, `bgra8`, 3.69 MB/frame
- `/zed/zed_node/{left,right}/image_rect_color/compressed` — `sensor_msgs/CompressedImage`, JPEG, ~165 KB/frame

Use the compressed topics. The raw ones are 3.69 MB per frame per eye; a stereo pair of
those is roughly 900 Mbit/s on the wire and the publish rate degrades to 15-17 Hz.

## Known limitations

- The Quest runs one immersive app at a time, so this viewer and the existing teleop APK
  cannot run simultaneously.
- For the full operator bring-up procedure including WebXR teleop poses, see [`docs/webxr-teleop-bringup.md`](../../docs/webxr-teleop-bringup.md).
- Per-eye rate halves from ~26 Hz to ~16 Hz when both eyes are subscribed, which points at a
  publisher-side encode/DDS limit rather than the network or the headset.
- The image is head-locked (drawn in NDC per eye). Fine for a probe; a world-locked quad or a
  WebXR quad layer would be the next step.
