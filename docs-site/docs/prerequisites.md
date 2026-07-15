# Prerequisites

Before you touch any hardware, make sure your machine and repository checkout meet these requirements.

## Hardware

- **CPU**: amd64/x86_64 architecture, minimum 8 physical cores (required for FCI communication with
  Franka robots).
- **RAM**: minimum 8 GB, 16 GB recommended for comfortable development with Docker + ROS 2 services.
- **Network I/O**: a wired Ethernet interface with a fast, reliable connection to the Franka robot
  controller. Each arm needs a reachable static `<robot-ip>` in your station config.
- **USB I/O**: sufficient USB 3.0 ports for connected devices such as cameras.
- **GPU**: an NVIDIA GPU with CUDA support — **required** for ZED camera GPU acceleration.
- **Storage**: at least 70 GB of free disk space, plus additional space for recorded episodes.

## Software

- **Docker Engine** and **Docker Compose**.
- **NVIDIA driver** + **nvidia-container-toolkit**, needed for GPU-accelerated services such as the ZED
  driver. See `services/sensors/zed-camera/README.md` in the repo for the full install and
  troubleshooting steps.
- **ROS 2 Jazzy** is used *inside* the service containers — you do not need ROS 2 installed on the host
  for the containerized flow described in this guide.

!!! note
    Check for the NVIDIA Container Toolkit with `dpkg -l | grep nvidia-container-toolkit`. If it's
    missing, the ZED Camera README walks through adding the NVIDIA apt repository and configuring the
    `nvidia` Docker runtime.

## One-time bootstrap

Clone the repository, then run the following from the repo root.

!!! warning "Use a native terminal"
    Run these first steps in a real terminal, not the VS Code integrated terminal, if VS Code was
    installed as a Snap on your machine.

```bash
# Installs the go-task CLI and makes service entrypoint scripts executable
./bootstrap.sh && bash

# Installs shared tooling: go, jq, uv, ruff, shfmt, tilt, yq
task install:dependencies

# Initialize third-party submodules (oculus_reader, zed-ros2-wrapper, realsense, ...)
git submodule update --init
```

Once bootstrap completes, switch into the station folder and edit its configs to match your hardware:

```bash
cd deployments/fr3_station
```

!!! tip
    Individual services under `services/` also ship their own `README.md` files with service-specific
    development notes — worth a skim if something in a later step doesn't match your setup.

---

Next: [Connect the robot](connect-robot.md){ .md-button }
