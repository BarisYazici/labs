#!/usr/bin/env bash
# THROWAWAY SPIKE launcher. Runs the stereo bridge in the existing data-collection image
# (it already has rclpy + fastapi) on the host network so it can reach ROS domain 34, then
# points the headset's localhost at it so WebXR sees a trusted origin.
set -euo pipefail

PORT="${PORT:-4100}"
POSE_PORT="${POSE_PORT:-4102}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-34}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if command -v adb >/dev/null && [ -n "$(adb devices | awk 'NR>1 && $2=="device"')" ]; then
  adb reverse "tcp:${PORT}" "tcp:${PORT}"
  echo "adb reverse: headset localhost:${PORT} -> this host :${PORT}"
  adb reverse "tcp:${POSE_PORT}" "tcp:${POSE_PORT}"
  echo "adb reverse: headset localhost:${POSE_PORT} -> this host :${POSE_PORT} (poses)"
else
  echo "WARNING: no adb device; WebXR will refuse an insecure origin over the LAN IP." >&2
fi

TTY_FLAGS=()
[ -t 0 ] && TTY_FLAGS=(-it)

exec docker run --rm "${TTY_FLAGS[@]}" \
  --name quest-stereo-spike \
  --network host \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID}" \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v "${HERE}:/spike:ro" \
  --entrypoint bash \
  registry.localhost/labs/data-collection:latest \
  -lc "source /opt/ros/jazzy/setup.bash && exec /workspace/.venv/bin/python3 /spike/server.py --port ${PORT}"
