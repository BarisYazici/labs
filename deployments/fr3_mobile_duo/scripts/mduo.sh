#!/usr/bin/env bash
# Run a ROS 2 command inside the fr3_mobile_duo stack (ROS_DOMAIN_ID 59, workspace
# overlay sourced). Source this file, then call `mduo '<ros2 ...>'`.
#
#   source deployments/fr3_mobile_duo/scripts/mduo.sh
#   mduo 'ros2 control list_controllers'
#
# CTR overrides the container (default: the mobile franka-robot).
mduo() {
  docker exec -i "${CTR:-franka-robot-mobile}" bash -lc \
    "source /opt/ros/jazzy/setup.bash && source /workspace/src/install/setup.bash && $*"
}
