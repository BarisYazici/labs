# Connect the cameras

`fr3_station` observes the workspace with three **Stereolabs ZED** stereo cameras (two exterior views
+ one wrist-mounted view) — no RealSense hardware is used on this rig. The `zed-camera` service reads
its configuration from `deployments/fr3_station/config_zed_camera.yml`.

## The `zed-cameras` config

`config_zed_camera.yml` defines a list under `zed-cameras`, one entry per physical camera. Each entry
has a `ros2_launch_args` block (passed as launch arguments to `zed_camera.launch.py`) plus shared
capture/publish settings pulled in via a YAML anchor:

```yaml
zed-cameras:
  - ros2_launch_args:
      camera_name: exterior_1
      camera_model: zed2i
      serial_number: 'xxxxxxxxxxxx'
    <<: *common_camera_parameters
  - ros2_launch_args:
      camera_name: exterior_2
      camera_model: zed2i
      serial_number: 'xxxxxxxxxxxx'
    <<: *common_camera_parameters
  - ros2_launch_args:
      camera_name: wrist
      camera_model: zedm
      serial_number: 'xxxxxxxxxxxx'
    <<: *common_camera_parameters
```

- **`camera_name`** — namespace prefix for this camera's topics (e.g. `exterior_1`, `exterior_2`,
  `wrist`); resulting topics look like `/<camera_name>/zed_node/rgb/image_rect_color`.
- **`serial_number`** — the ZED SDK serial of the physical unit this entry should bind to.
- **`camera_model`** — one of `zed`, `zedm`, `zed2`, `zed2i`, `zedx`, `zedxm`, ... (`fr3_station` uses
  `zed2i` for the two exterior cameras and `zedm` for the wrist camera).
- **Resolution / frame rate / streams** are set in the shared `common_camera_parameters` anchor rather
  than per-camera — `fr3_station` publishes `CUSTOM` resolution at a `2.0` downscale off an `HD720`
  grab (i.e. 640x360) at 30 fps, RGB-only, with depth/point-cloud/positional-tracking all disabled to
  save GPU and bandwidth across three simultaneous streams. `exterior_1`/`exterior_2` are
  interchangeable — swap them if left/right ends up physically reversed.

!!! note
    `exterior_1`/`exterior_2` are swappable, but `camera_name` must otherwise stay in sync with the
    topic names referenced elsewhere (e.g. `config_station.yml`, `config_data_recorder.yml`) — see
    `deployments/README.md` in the repo for how those cross-references work.

## Finding and setting a serial number

Serials are auto-detected from the connected camera's USB HID interface and match the number the ZED
SDK reports. On a fresh setup, `example_station`'s reference config uses a placeholder serial
(`xxxxxxxxxxxx`) that you replace per camera — real fr3_station serials look like plain 8-digit numbers
(e.g. `xxxxxxxxxxxx`).

To find yours:

1. Plug in one camera at a time so you can tell them apart.
2. Start just the camera service and check its logs — one `zed-camera` container launches all
   cameras listed in `config_zed_camera.yml`, and the wrapper logs the serial number of each camera
   it opens:
   ```bash
   docker compose up -d zed-camera
   docker logs -f zed-camera
   ```
3. Copy that serial into the matching `serial_number` field in `config_zed_camera.yml`, replacing the
   `xxxxxxxxxxxx` placeholder.

See `services/sensors/zed-camera/README.md` in the repo for the full config reference and the
`ZED_CAMERA_CONFIG_FILE` override.

## Verify a camera is streaming

With the `zed-camera` service (or the whole `cameras` profile) running, visualize a topic directly:

```bash
python src/helpers/visualize_ros_camera_topic.py --topic /zed/zed_node/left/image_rect_color
```

Swap the topic for one of your configured cameras, e.g.
`/exterior_1/zed_node/rgb/image_rect_color`, to check that specific view. You should also see each
camera's stream and a green status indicator in the Data Collection UI once the pipeline is up.

!!! note "Recording uses an H.264 packet-copy path"
    `fr3_station`'s `data-recorder` subscribes to the ZED wrapper's already-encoded
    `.../rgb/image_rect_color/ffmpeg` topic (H.264) instead of raw `bgra8` images, and
    `data-processor` packet-copies that stream into the processed dataset without re-encoding. This
    keeps raw MCAPs roughly 40x smaller for three simultaneous camera streams. See the H.264 capture
    path (the "Camera recording (H.264 capture path)" section of `deployments/fr3_station/README.md`
    in the repo) for the full mechanism.

!!! tip "RealSense is out of scope here"
    LABS also supports Intel RealSense cameras (`config_realsense_camera.yml`,
    `realsense-camera-wrist` service) for other rigs such as `example_station`. The single-arm
    `fr3_station` deployment used in this guide is ZED-only, so RealSense setup isn't covered on this
    page.

---

Next: [Connect the VR headset](connect-vr-headset.md){ .md-button }
