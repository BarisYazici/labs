#!/bin/bash
# franka-spine entrypoint: upstream franka_spine_server against SPINE_IP.
#
# spine.launch.py takes spine_ip/namespace as LAUNCH ARGUMENTS (there is no
# config-file interface upstream), so configuration is by environment here --
# which is also what makes sim-vs-real a pure .env change.
set -e

source /opt/ros/jazzy/setup.bash
source /workspace/src/install/setup.bash

if [ -z "${SPINE_IP:-}" ]; then
  echo "FATAL: SPINE_IP is not set. franka_spine_node raises ValueError on an empty spine_ip." >&2
  exit 1
fi

echo "franka-spine: https://${SPINE_IP}/spine/api  namespace='${SPINE_NAMESPACE:-}'"

# spine.launch.py's own `namespace` launch argument already defaults to ''
# (empty). Passing `namespace:=` with an empty value is a MALFORMED launch
# argument to `ros2 launch` (it requires <name>:=<value> with a non-empty
# value), so the arg is only forwarded when SPINE_NAMESPACE is actually set.
LAUNCH_ARGS=(spine_ip:="${SPINE_IP}")
if [ -n "${SPINE_NAMESPACE:-}" ]; then
  LAUNCH_ARGS+=(namespace:="${SPINE_NAMESPACE}")
fi

exec ros2 launch franka_spine_server spine.launch.py "${LAUNCH_ARGS[@]}"
