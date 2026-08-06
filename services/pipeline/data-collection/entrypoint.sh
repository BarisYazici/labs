#!/bin/bash

# set -euo pipefail

# Tuning DDS for large messages
sudo sysctl -w net.core.rmem_max=2147483647
sudo sysctl -w net.ipv4.ipfrag_high_thresh=134217728
sudo sysctl -w net.ipv4.ipfrag_time=3

# Print ROS environment variables in interactive shells
echo "echo ROS_DOMAIN_ID: \$ROS_DOMAIN_ID" >>~/.bashrc
echo "echo RMW_IMPLEMENTATION: \$RMW_IMPLEMENTATION" >>~/.bashrc
echo "echo CYCLONEDDS_URI: \$CYCLONEDDS_URI" >>~/.bashrc

source /opt/ros/jazzy/setup.bash
echo "source /opt/ros/jazzy/setup.bash" >>~/.bashrc

# franka_spine_msgs (mobile-duo lift spine, colcon-built in data-collection.dockerfile's
# deps stage). fr3_droid deployments never call spine services, but the workspace is
# normally built into this shared image, so source it when it is there. It is absent
# only from an image built with --build-arg WITH_SPINE_MSGS=0 (offline build);
# RosSpineClient.__init__ imports franka_spine_msgs.srv lazily and
# build_platform_service tolerates it being missing, so this is defense in depth, not
# the only thing standing between a missing module and a crash-looping container.
if [ -f /workspace/franka_ros2_src/install/setup.bash ]; then
  source /workspace/franka_ros2_src/install/setup.bash
  echo "source /workspace/franka_ros2_src/install/setup.bash" >>~/.bashrc
else
  echo "franka_spine_msgs workspace absent (WITH_SPINE_MSGS=0 build); spine client degrades"
fi

# For debugging
# sleep infinity

uv run src/main.py --ros-args --log-level rmw_cyclonedds_cpp:=ERROR
