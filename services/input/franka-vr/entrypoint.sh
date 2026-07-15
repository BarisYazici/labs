#!/bin/bash
# franka-vr entrypoint: ROS 2 Jazzy, then launch the VR teleop node.
# RMW_IMPLEMENTATION comes from the compose env (CycloneDDS by default, Zenoh follow-on).

source /opt/ros/jazzy/setup.bash
source /workspace/franka_ros2_src/install/setup.bash   # franka_msgs
source /workspace/install/setup.bash                   # franka_vr

# Make the per-deployment config visible to the launch file.
CFG_DIR=/workspace/install/franka_vr/share/franka_vr/config
mkdir -p "${CFG_DIR}"
cp -f config_vr.yml "${CFG_DIR}/config_vr.yaml" 2>/dev/null || true

# For debugging:
# sleep infinity

ros2 launch franka_vr main.launch.py
