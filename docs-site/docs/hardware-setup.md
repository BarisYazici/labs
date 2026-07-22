# Hardware Setup & Wiring

`fr3_droid` is a single-computer variant of the DROID setup: there's **no NUC**. One Linux
workstation with an NVIDIA GPU (required for the ZED SDK) runs robot control (1 kHz FCI),
cameras, recording, and the web UI, and optionally connects out to a remote GPU server for policy
inference.

![Hardware setup](assets/hardware-setup.svg)

## Wiring

| Device | Connection | Notes |
|---|---|---|
| Franka FR3 controller | Direct Ethernet to a dedicated NIC | Robot at `172.16.0.2` on the `172.16.0.x` subnet, FCI at 1 kHz. Release the e-stop before bring-up. |
| Robotiq 2F-85 | RS-485 via FTDI USB adapter (`/dev/serial/by-id/usb-FTDI_USB_TO_RS-485_...`) | Mounted on the flange, driven by the `robotiq-gripper` service — `franka_ros2` runs with `load_gripper: false`. |
| ZED cameras ×3 | USB 3.0 | `exterior_1` ZED 2i, S/N `31535196`; `exterior_2` ZED 2i, S/N `38759518`; `wrist` ZED Mini, S/N `14147769`. HD720 @ 30 fps, H.264. |
| Meta Quest 3 | `adb` over USB (default) or Wi-Fi (`OCULUS_READER_IP` in `.env`) | See [Connect the VR headset](connect-vr-headset.md). |
| Remote GPU server (optional) | LAN | `GPU_INFER_ENDPOINT=ws://<host>:8765` for policy inference. |

## Camera placement

The two exterior ZED 2i cameras sit on tripods flanking the workspace, angled to give overlapping
coverage of the task area. The ZED Mini rides on the FR3 flange as the wrist camera. See
[Connect the cameras](connect-cameras.md) for the per-camera config and serial-to-name mapping.

## Headset placement

The Quest sits on a stand aimed at the workspace so the pose stream keeps running even when it's
not being worn — proximity auto-sleep is disabled over `adb` for this reason. See
[Connect the VR headset](connect-vr-headset.md) for the full pairing and mapping story.

## Real-time tuning and CPU isolation

The workstation runs a best-effort RT setup rather than a PREEMPT_RT kernel: `host_rt_tune.sh`
sets the CPU governor to `performance` and disables RT throttling. Docker Compose `cpuset` pinning
is opt-in and disabled by default (no pinning), controlled by `FR3_RT_CPUSET`/`FR3_NON_RT_CPUSET`
in `deployments/fr3_droid/.env`; leave both unset on laptops/small machines. On a >=16-thread
workstation tuned with `isolcpus=6,7,14,15` (see `deployments/common/host_rt_tune.sh`), set
`FR3_RT_CPUSET=6,7,14,15` so the `franka-robot` FCI control loop isn't competing with the rest of
the stack for those cores, and `FR3_NON_RT_CPUSET=0-5,8-13` for the non-RT containers. See
[Start teleoperation](start-teleop.md#2-apply-host-real-time-tuning) for the exact command and
preflight behavior, and [Prerequisites](prerequisites.md) for the underlying CPU/GPU/USB
requirements this tuning assumes.
