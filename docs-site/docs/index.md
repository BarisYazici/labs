# LABS — FR3 VR Teleoperation Setup

## What is LABS

**LABS** (**L**earning & **A**cquisition of **B**ehaviors **S**uite) is a microservice-driven robotics
data-orchestration platform. It coordinates actuators, sensors, and input devices in a unified pipeline:
you drive a web UI that triggers ROS 2 recording of your robot session, episodes are saved in **MCAP**
format, and you can then export them as **LeRobot** datasets for model training.

## What you'll build here

By the end of this guide you will be teleoperating a **Franka FR3** arm with a **Meta Quest** headset,
recording episodes through the Data Collection UI, on the unified **`fr3_droid`** deployment — a
single-FR3 rig with ZED cameras, VR and policy sources, runtime mux switching, the full data
pipeline, and offline episode replay.

!!! warning "One hardware-target writer"
    VR and policy run together, but publish separate source topics. `control-source-mux`
    grants runtime ownership to one source and alone publishes arm/gripper follower targets.
    Policy mode disables recording.

## How this guide is organized

Work through the pages in order:

1. [Prerequisites](prerequisites.md) — hardware, software, and one-time bootstrap.
2. [Hardware setup](hardware-setup.md) — wiring the workstation, robot, cameras, and headset.
3. [Connect the robot](connect-robot.md) — network the FR3 controller and verify FCI access.
4. [Connect the cameras](connect-cameras.md) — mount and configure the ZED stereo cameras.
5. [Connect the VR headset](connect-vr-headset.md) — pair the Meta Quest for teleoperation input.
6. [Start teleoperation](start-teleop.md) — bring up the stack and record your first episode.
7. [Operator UI guide](operator-ui.md) — a tour of the Collect, Episodes, and Inference pages.
8. [Review recorded episodes](review-recorded-episodes.md) — inspect robot motion, cameras,
   torques, and gripper state.
9. [Run policy inference](run-policy-inference.md) — safely start a supported remote policy.
10. [Managing the stack](common-commands.md) — day-to-day `task` commands, logs, and shells.
11. [Troubleshooting](troubleshooting.md) — common failure modes and how to recover.

## Architecture

![LABS architecture](assets/labs-architecture.svg)

!!! tip
    Run `task -l` from `deployments/fr3_droid/` at any time to list the
    tasks available for that station.

---

Next: [Prerequisites](prerequisites.md){ .md-button }
