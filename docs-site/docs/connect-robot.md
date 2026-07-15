# Connect the robot

Before starting any services, bring the Franka FR3 arm itself online: powered, brakes released, and
the Franka Control Interface (FCI) enabled. This is a one-time-per-session step done through the
Franka Desk web UI, not through LABS.

!!! note "Prerequisites"
    - The robot controller is powered on.
    - The e-stop is released (not latched).
    - Your machine has a wired Ethernet link to the robot controller, reachable at its `<robot-ip>`
      (see [Prerequisites](prerequisites.md#hardware)).

## 1. Open Franka Desk

Point a browser at the robot controller's Desk interface:

```text
https://<robot-ip>/desk
```

Replace `<robot-ip>` with your robot's actual address (for example the fixed IP configured in the
robot's network settings).

## 2. Unlock the joint brakes

In Desk, unlock the joint brakes so the arm can move under gravity compensation.

## 3. Enable FCI

Still in Desk, enable the **Franka Control Interface (FCI)**. This is what allows `franka_ros2` /
`libfranka` on your machine to open a control connection to the arm.

!!! warning "Safety"
    Once FCI is enabled and a controller activates, the arm is **torque-controlled** and will move
    under program control. Keep the workspace clear of obstacles and people, and keep a hand near the
    e-stop for the remainder of setup and every session afterward.

## 4. Point LABS at the robot

Set `robot_ip` for the FR3 entry in `deployments/fr3_station/config_franka_robot.yml`:

```yaml
FR3:
  namespace: "fr3"
  robot_ip: "<robot-ip>"
  arm_id: "fr3"
```

This is the same file the `franka-robot` container reads at startup — the `robot_ip` key must match
the address you unlocked and enabled FCI on above.

!!! note "What "ready" means before the next steps"
    Before `franka-robot` can hand control to teleop, the robot must **not** be in `USER_STOPPED` /
    error state, and **FCI must be enabled** (the FCI control connection listens on TCP port `1337`).
    Beyond that, LABS' `controller-coordinator` service — not Desk — drives the FR3's *ros2_control*
    lifecycle through the stages Idle → Ready (gravity compensation) → Following (joint tracking) once
    the stack starts. That handshake and the recovery steps for a `USER_STOPPED` robot are covered on
    the Start-teleoperation and Troubleshooting pages.

---

Next: [Connect the cameras](connect-cameras.md){ .md-button }
