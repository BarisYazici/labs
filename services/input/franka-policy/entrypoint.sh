#!/bin/bash
# franka-policy entrypoint: ROS 2 Jazzy, then launch the remote-inference node.
# RMW_IMPLEMENTATION comes from the compose env (CycloneDDS by default, Zenoh follow-on).
# GPU_INFER_ENDPOINT (compose env) points the TransportClient at the remote ACT server.

source /opt/ros/jazzy/setup.bash
source /workspace/franka_ros2_src/install/setup.bash   # franka_msgs
source /workspace/install/setup.bash                   # franka_policy

# Make the per-deployment config visible to the launch file.
CFG_DIR=/workspace/install/franka_policy/share/franka_policy/config
mkdir -p "${CFG_DIR}"
cp -f config_policy.yml "${CFG_DIR}/config_policy.yaml" 2>/dev/null || true

# For debugging:
# sleep infinity

ros2 launch franka_policy main.launch.py
