#!/bin/bash
# franka-robot entrypoint: ROS 2 Jazzy + Zenoh, launch the joint follower.

source /opt/ros/jazzy/setup.bash
echo "source /opt/ros/jazzy/setup.bash" >>~/.bashrc

source /workspace/src/install/setup.bash
echo "source /workspace/src/install/setup.bash" >>~/.bashrc

# RMW_IMPLEMENTATION comes from the compose env (CycloneDDS by default, Zenoh follow-on).
echo "echo RMW_IMPLEMENTATION: \$RMW_IMPLEMENTATION" >>~/.bashrc

# Copy config file to the package share dir (yml -> yaml) so ros2 launch finds it.
CFG=/workspace/src/install/franka_follower_controllers/share/franka_follower_controllers/config/config_franka_robot.yaml
cp config_franka_robot.yml "${CFG}"

# For debugging:
# sleep infinity

ros2 launch franka_follower_controllers follower.launch.py config_file:="${CFG}"
