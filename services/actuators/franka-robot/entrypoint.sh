#!/bin/bash
# franka-robot entrypoint: ROS 2 Jazzy + Zenoh, launch the joint follower.

source /opt/ros/jazzy/setup.bash
echo "source /opt/ros/jazzy/setup.bash" >>~/.bashrc

source /workspace/src/install/setup.bash
echo "source /workspace/src/install/setup.bash" >>~/.bashrc

# RMW_IMPLEMENTATION comes from the compose env (CycloneDDS by default, Zenoh follow-on).
echo "echo RMW_IMPLEMENTATION: \$RMW_IMPLEMENTATION" >>~/.bashrc

# Which launch file + config basename to use. Defaults reproduce the fr3_droid
# single-arm stack exactly; the fr3_mobile_duo deployment sets
# LAUNCH_FILE=mobile_follower.launch.py.
LAUNCH_FILE="${LAUNCH_FILE:-follower.launch.py}"
CONFIG_BASENAME="${CONFIG_BASENAME:-config_franka_robot}"

# Copy config file to the package share dir (yml -> yaml) so ros2 launch finds it.
CFG=/workspace/src/install/franka_follower_controllers/share/franka_follower_controllers/config/${CONFIG_BASENAME}.yaml
cp "${CONFIG_BASENAME}.yml" "${CFG}"

# For debugging:
# sleep infinity

# Optional extra `name:=value` launch arguments, word-split on purpose. Empty by
# default, so the fr3_droid command line is byte-identical to before this existed.
# fr3_mobile_duo uses it for the single-arm degraded mode
# (LAUNCH_ARGS="cross_arm_collision:=false" when one FR3 is powered off) -- see
# deployments/fr3_mobile_duo/README.md.
# shellcheck disable=SC2086
ros2 launch franka_follower_controllers "${LAUNCH_FILE}" config_file:="${CFG}" ${LAUNCH_ARGS:-}
