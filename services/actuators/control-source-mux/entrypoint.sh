#!/bin/bash
set -e

source /opt/ros/jazzy/setup.bash
source /workspace/franka_ros2_src/install/setup.bash
source /workspace/install/setup.bash

CFG_DIR=/workspace/install/control_source_mux/share/control_source_mux/config
mkdir -p "${CFG_DIR}"
cp -f config_control_source_mux.yml \
  "${CFG_DIR}/config_control_source_mux.yaml"

exec ros2 launch control_source_mux main.launch.py namespace:="${MUX_NAMESPACE:-/fr3}"
