# LABS — FR3 VR Teleoperation Setup

## What is LABS

**LABS** (**L**earning & **A**cquisition of **B**ehaviors **S**uite) is a microservice-driven robotics
data-orchestration platform. It coordinates actuators, sensors, and input devices in a unified pipeline:
you drive a web UI that triggers ROS 2 recording of your robot session, episodes are saved in **MCAP**
format, and you can then export them as **LeRobot** datasets for model training.

## What you'll build here

By the end of this guide you will be teleoperating a **Franka FR3** arm with a **Meta Quest** headset,
recording episodes through the Data Collection UI, on the **`fr3_station`** deployment — a single-FR3
rig with ZED cameras, VR input, and the full data pipeline.

!!! warning "fr3_station vs. fr3_inference"
    `fr3_station` (VR teleoperation + data collection) and `fr3_inference` (remote ACT policy inference)
    share **one physical robot**. The two deployments are mutually exclusive — only one may be running
    against the arm at a time. Make sure any inference stack is stopped before bringing up `fr3_station`.

## How this guide is organized

Work through the pages in order:

1. [Prerequisites](prerequisites.md) — hardware, software, and one-time bootstrap.
2. Connect the robot — network the FR3 controller and verify FCI access. *(coming next)*
3. Connect the cameras — mount and configure the ZED stereo cameras. *(coming next)*
4. Connect the VR headset — pair the Meta Quest for teleoperation input. *(coming next)*
5. Start teleoperation — bring up the stack and record your first episode. *(coming next)*
6. Managing the stack — day-to-day `task` commands, logs, and shells. *(coming next)*
7. Troubleshooting — common failure modes and how to recover. *(coming next)*

## Architecture

![LABS architecture](assets/labs-architecture.svg)

!!! tip
    Run `task -l` from a deployment directory (e.g. `deployments/fr3_station/`) at any time to list the
    tasks available for that station.

---

Next: [Prerequisites](prerequisites.md){ .md-button }
