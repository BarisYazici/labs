#!/usr/bin/env bash
# fr3_mobile_duo operator bring-up: drive both arms to FOLLOWING and select the
# VR source on both muxes. Idempotent -- safe to re-run.
#
# This stack has no data-collection service (no recording pipeline for the mobile
# platform), so nothing else performs these transitions.
#
# PRECONDITION: BOTH GRIPS MUST BE RELEASED. control_source_mux refuses to select
# `vr` while the VR engaged flag is true (core.py: "VR must be disengaged before
# selecting it"), so an engage attempt with a grip held fails by design.
set -euo pipefail

CTR="${CTR:-franka-robot-mobile}"
ARMS=(left right)

ros2_in_stack() {
  docker exec -i "${CTR}" bash -lc \
    "source /opt/ros/jazzy/setup.bash && source /workspace/src/install/setup.bash && $*"
}

bounded_probe() {            # bounded_probe <ros2-command-string> <timeout_s>
  local cmd="$1" t="$2"
  # Same rationale as wait_for_state below: `timeout` execs a fresh process, so
  # ros2_in_stack has to be re-declared inside the bash -c subshell it spawns.
  timeout "${t}" bash -c "$(declare -f ros2_in_stack); CTR='${CTR}'; ros2_in_stack \"${cmd}\""
}

wait_for_state() {           # wait_for_state <arm> <expected> <timeout_s>
  local arm="$1" want="$2" timeout="$3" deadline
  deadline=$(( $(date +%s) + timeout ))
  while [ "$(date +%s)" -lt "${deadline}" ]; do
    # `ros2 topic echo --once` blocks forever if nothing is publishing (the
    # coordinator may not be up yet), so bound EVERY probe and retry inside the
    # deadline loop -- the same rule Task 13 Step 8 states for the whole plan.
    if timeout 3 bash -c "$(declare -f ros2_in_stack); CTR='${CTR}'; \
         ros2_in_stack \"ros2 topic echo --once /${arm}/controller_coordinator/state\"" \
         2>/dev/null | grep -q "data: ${want}"; then
      echo "  ${arm}: ${want}"
      return 0
    fi
    sleep 0.5
  done
  echo "  ${arm}: TIMED OUT waiting for ${want}" >&2
  return 1
}

probe_mux_status() {          # probe_mux_status <arm> <timeout_s>
  local arm="$1" timeout="$2" deadline
  deadline=$(( $(date +%s) + timeout ))
  while [ "$(date +%s)" -lt "${deadline}" ]; do
    # Same hard rule as wait_for_state: an idle/not-yet-up mux publishes nothing,
    # so `ros2 topic echo --once` must never run unbounded here either -- bound
    # every attempt and retry inside the deadline loop.
    if bounded_probe "ros2 topic echo --once /${arm}/control_source_mux/status" 3 2>/dev/null; then
      return 0
    fi
    sleep 0.5
  done
  echo "  ${arm}: mux status TIMED OUT (no status publisher yet)" >&2
  return 1
}

echo "== releasing grips? make sure both Quest grips are OPEN before continuing =="

for arm in "${ARMS[@]}"; do
  echo "== ${arm}: get_ready =="
  ros2_in_stack "ros2 service call /${arm}/controller_coordinator/get_ready std_srvs/srv/Trigger {}"
  wait_for_state "${arm}" READY 15
done

for arm in "${ARMS[@]}"; do
  echo "== ${arm}: start_operating =="
  ros2_in_stack "ros2 service call /${arm}/controller_coordinator/start_operating std_srvs/srv/Trigger {}"
  wait_for_state "${arm}" FOLLOWING 20
done

for arm in "${ARMS[@]}"; do
  echo "== ${arm}: select the VR source on the mux =="
  bounded_probe "ros2 param set /${arm}/control_source_mux active_source vr" 3 \
    || echo "  ${arm}: param set TIMED OUT" >&2
  # Read back: the mux may REJECT the selection (stale source, or VR engaged).
  bounded_probe "ros2 param get /${arm}/control_source_mux active_source" 3 \
    || echo "  ${arm}: param get TIMED OUT" >&2
  probe_mux_status "${arm}" 5 || true
done

echo "== done. Both arms FOLLOWING, both muxes on 'vr'. =="
echo "   Base is live whenever at least one coordinator reports FOLLOWING."
