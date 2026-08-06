#!/usr/bin/env bash
# fr3_mobile_duo operator recovery. Idempotent; safe to re-run.
#
#   spine  -> fault_reset + switch_on  (faults are SURFACED, never auto-retried -- spec section 5)
#   arms   -> coordinator stop -> get_ready -> start_operating, which re-activates
#             joint_follower_controller and clears its latched FAULT_HOLD
#
# PRECONDITION: both Quest grips RELEASED (the mux refuses to select `vr` while engaged).
#
# Every ros2 call below is timeout-bounded: a service call to a node that is not running
# (spine not up, controller not loaded) or a topic echo with no publisher would otherwise
# block forever -- the same rule engage.sh documents for its own probes.
set -euo pipefail

CTR="${CTR:-franka-robot-mobile}"
ARMS=(left right)

ros2_in_stack() {
  docker exec -i "${CTR}" bash -lc \
    "source /opt/ros/jazzy/setup.bash && source /workspace/src/install/setup.bash && $*"
}

bounded_probe() {            # bounded_probe <ros2-command-string> <timeout_s>
  local cmd="$1" t="$2"
  # `timeout` execs a fresh process, so ros2_in_stack has to be re-declared inside
  # the bash -c subshell it spawns.
  timeout "${t}" bash -c "$(declare -f ros2_in_stack); CTR='${CTR}'; ros2_in_stack \"${cmd}\""
}

echo "== spine: fault_reset + switch_on =="
bounded_probe "ros2 service call /franka_spine_node/fault_reset franka_spine_msgs/srv/FaultReset {}" 3 || \
  echo "  (spine not running or already clear)"
bounded_probe "ros2 service call /franka_spine_node/switch_on franka_spine_msgs/srv/SwitchOn {}" 3 || true
bounded_probe "ros2 service call /franka_spine_node/get_state franka_spine_msgs/srv/GetSpineState {}" 3 || \
  echo "WARNING: spine get_state failed/timed out -- continuing with arm recovery; check the spine service" >&2

for arm in "${ARMS[@]}"; do
  echo "== ${arm}: state before recovery =="
  bounded_probe "ros2 topic echo --once /${arm}_joint_follower_controller/state" 3 || \
    echo "  (controller inactive - nothing publishing)"
  echo "== ${arm}: stop -> get_ready =="
  bounded_probe "ros2 service call /${arm}/controller_coordinator/stop std_srvs/srv/Trigger {}" 3
  bounded_probe "ros2 service call /${arm}/controller_coordinator/get_ready std_srvs/srv/Trigger {}" 3
done

echo "== re-engaging =="
exec bash "$(dirname "$0")/engage.sh"
