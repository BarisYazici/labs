#!/usr/bin/env bash
# Prove the fr3_droid stack is unaffected by the fr3_mobile_duo work.
# Run from the repo root. Exits non-zero on the first regression.
set -euo pipefail
cd "$(dirname "$0")/.."
fail=0
check() { if eval "$2"; then echo "OK   $1"; else echo "FAIL $1"; fail=1; fi; }

echo "--- 1. fr3_droid deployment files are untouched on this branch ---"
check "deployments/fr3_droid has no diff vs droid-inference-support" \
  "git diff --quiet droid-inference-support -- deployments/fr3_droid"

echo "--- 2. shared configs still select the legacy paths ---"
check "fr3_droid config_vr.yml declares no arms:"     "! grep -q '^ *arms:' deployments/fr3_droid/config_vr.yml"
check "fr3_droid config_vr.yml declares no base:"     "! grep -q '^ *base:' deployments/fr3_droid/config_vr.yml"
check "fr3_droid config_vr.yml declares no lift:"     "! grep -q '^ *lift:' deployments/fr3_droid/config_vr.yml"
check "fr3_droid coordinator sets no CM override"     "! grep -q 'controller_manager_namespace' deployments/fr3_droid/config_controller_coordinator.yml"
check "fr3_droid coordinator sets no state override"  "! grep -q 'controller_state_topic' deployments/fr3_droid/config_controller_coordinator.yml"
check "fr3_droid compose sets no MUX_NAMESPACE"       "! grep -q 'MUX_NAMESPACE' deployments/fr3_droid/docker-compose.yml"
check "fr3_droid compose sets no LAUNCH_FILE"         "! grep -q 'LAUNCH_FILE' deployments/fr3_droid/docker-compose.yml"
check "fr3_droid compose sets no CONFIG_BASENAME"     "! grep -q 'CONFIG_BASENAME' deployments/fr3_droid/docker-compose.yml"

echo "--- 2b. example_station (the other consumer of the shared launchers) ---"
check "example_station has no diff"                   "git diff --quiet droid-inference-support -- deployments/example_station"
check "example_station coordinator: no overrides" \
  "! grep -qE 'controller_manager_namespace|controller_state_topic' deployments/example_station/config_controller_coordinator.yml"

echo "--- 2c. the SHARED controller config must not gain a mobile-only key ---"
# arm_prefix belongs in mobile_follower_controllers.yaml ONLY. If it leaked into
# follower_controllers.yaml it would change fr3_droid's claimed interface names.
check "follower_controllers.yaml has no arm_prefix" \
  "! grep -q 'arm_prefix' services/actuators/franka-robot/src/franka_follower_controllers/config/follower_controllers.yaml"
check "mobile_follower_controllers.yaml HAS arm_prefix" \
  "grep -q 'arm_prefix' services/actuators/franka-robot/src/franka_follower_controllers/config/mobile_follower_controllers.yaml"
check "follower.launch.py is untouched" \
  "git diff --quiet droid-inference-support -- services/actuators/franka-robot/src/franka_follower_controllers/launch/follower.launch.py"

echo "--- 2d. franka_vr construction order (ARCHITECTURE.md section 9.10) ---"
# Production order: the reader/adb link is opened FIRST, then proximity is disabled
# over it ("right after VRPolicy opens the adb link"). Compare the two CALL SITES
# inside __init__ -- comparing def-line positions would compare the wrong things.
check "adb link opened before quest proximity is disabled" \
  "python3 - <<'"'"'PYEOF'"'"'
import sys
src = open('services/input/franka-vr/src/franka_vr/vr_teleop_node.py').read()
init = src[src.index('def __init__(self)'):src.index('\n    def ', src.index('def __init__(self)') + 1)]
try:
    reader = init.index('self._reader = _make_oculus_reader(')
    proximity = init.index('disable_quest_proximity(self.get_logger())')
except ValueError as exc:
    print('call site not found in __init__:', exc)
    sys.exit(1)
sys.exit(0 if reader < proximity else 1)
PYEOF"

# Accepted fr3_droid deviations (spec Section 5). The header's single CONTROL MODE
# badge becomes a single registry-sourced health chip. Specifically:
#   1. Label -- CONTROL MODE -> the unit name (FR3), because the strip is now per-unit.
#   2. Value -- Teleop -> "Teleop . FOLLOWING": the chip now carries the coordinator
#      state alongside the mux source, which the old badge could not show.
#   3. Badge -> chips -- one badge becomes a healthChips()-driven list. For a
#      one-entry registry that list has exactly one element, so the rendered chip
#      count is unchanged.
#   4. Availability dot -- KEPT. Same bg-positive / bg-negative 2.5-unit dot as
#      Header/index.tsx:88-97, now fed per unit by chip.ok (the platform payload's
#      error === null) instead of controlMode.available.
#   5. New poll -- the header adds usePlatform at 2000 ms against /api/platform.
#      /api/v1/control-mode polling is unchanged, and on COLLECT this coexists with
#      the pre-existing usePollLoader(500).
# Nav items and every backend payload are unchanged for a one-entry registry,
# RobotRecovery keeps its parameterless payload and its position, and the Platform
# panel does not render for fr3_droid (showPlatformPanel requires >1 arm or a
# spine/base unit).
echo "--- 2e. fr3_droid needs ZERO new config for the platform registry ---"
check "fr3_droid config_station.yml declares no platform block" \
  "! grep -qE '^ *platform:' deployments/fr3_droid/config_station.yml"
check "fr3_droid config_data_collection.yml still declares inference" \
  "grep -q '^inference:' deployments/fr3_droid/config_data_collection.yml"

echo "--- 2f. the single-mux/single-namespace hardcodes are gone ---"
check "MUX_NODE constant deleted" \
  "! grep -rn 'MUX_NODE' services/pipeline/data-collection/src"
# Scoped to franka_robot.py on purpose: configs/inference.py keeps
# `namespace: str = "fr3"` as an overridable CONFIG FIELD default (Task 9), which is
# a different thing from a call-time default that silently addresses one arm.
check "no namespace=\"fr3\" call defaults remain in franka_robot.py" \
  "! grep -n 'namespace: str = \"fr3\"' services/pipeline/data-collection/src/services/franka_robot.py"
# Two documented VR-UI exceptions, excluded by path. Exactly two hardcoded topics
# survive this refactor, both VR-UI-only:
#   - src/services/vr_ui_event_relay.py:14 -- UI_EVENT_TOPIC = "/fr3/leader/vr/ui_event"
#   - src/state_machine/recording.py:47 -- the "/fr3/leader/vr/review_event" subscription
# They stay single-namespace because deployments/fr3_mobile_duo/config_vr.yml sets
# ui_navigation_enabled: false and review_events_enabled: false, so neither topic is
# ever published on this rig -- a registry-derived name would have nothing to bind to
# and would buy nothing today. Deriving them from the registry is deferred. Because
# these two are excluded BY PATH and not by pattern, a new /fr3/ hardcode anywhere
# else in src still fails the gate, which is the property this check exists for.
check "no hardcoded /fr3/ ROS name in the refactored surface" \
  "! grep -rn '\"/fr3/' services/pipeline/data-collection/src \
     | grep -v 'src/services/vr_ui_event_relay.py' \
     | grep -v 'src/state_machine/recording.py'"

echo "--- 3. the single-arm topic contract is byte-identical ---"
check "legacy_arm_config topic contract" \
  "python3 -m pytest services/input/franka-vr/tests/test_vr_source_topics.py -q >/dev/null"

echo "--- 4. every Python suite passes ---"
check "franka-vr tests"            "python3 -m pytest services/input/franka-vr/tests -q >/dev/null"
check "control-source-mux tests"   "python3 -m pytest services/actuators/control-source-mux/tests -q >/dev/null"
check "controller-coordinator tests" "python3 -m pytest services/actuators/controller-coordinator/tests -q >/dev/null"
check "franka-robot launch tests"  "python3 -m pytest services/actuators/franka-robot/src/franka_follower_controllers/tests -q >/dev/null"

echo "--- 4b. the pipeline suites pass (uv projects) ---"
check "data-collection tests" \
  "(cd services/pipeline/data-collection && uv run --frozen pytest -q --no-cov >/dev/null)"
check "data-processor tests" \
  "(cd services/pipeline/data-processor && uv run --frozen pytest -q --no-cov >/dev/null)"
check "data-collection-ui typecheck" \
  "(cd services/pipeline/data-collection-ui && npm run typecheck >/dev/null 2>&1)"
check "data-collection-ui lint" \
  "(cd services/pipeline/data-collection-ui && npm run lint >/dev/null 2>&1)"
check "data-collection-ui unit tests" \
  "(cd services/pipeline/data-collection-ui && npm test >/dev/null 2>&1)"

echo "--- 4c. fr3_droid's registry is the one-arm degenerate case ---"
check "fr3_droid station config yields exactly one arm, no spine/base, inference on" \
  "(cd services/pipeline/data-collection && uv run --frozen python -c \"
import sys; sys.path.insert(0, 'src')
from configs.station import StationConfig
from services.platform_registry import build_platform_registry
r = build_platform_registry(StationConfig.from_yaml('../../../deployments/fr3_droid/config_station.yml'))
assert r.arm_names == ('fr3',), r.arm_names
assert (r.has_spine, r.has_base, r.inference_enabled) == (False, False, True)
assert r.arm('fr3').mux_node == '/fr3/control_source_mux'
\")"

echo "--- 5. the fr3_droid images still build with their pinned versions ---"
check "franka-ros2:latest builds (v3.4.0)" \
  "docker compose -f services/base/franka-ros2/docker-compose.yml build franka-ros2 >/dev/null 2>&1"
check "franka-ros2:latest is at v3.4.0" \
  "docker run --rm registry.localhost/labs/franka-ros2:latest bash -lc 'cd /workspace/src/franka_ros2 && git describe --tags' | grep -q '^v3.4.0'"
check "franka-robot:latest builds" \
  "docker compose -f services/actuators/franka-robot/docker-compose.yml build franka-robot >/dev/null 2>&1"
check "franka-vr:latest builds" \
  "docker compose -f services/input/franka-vr/docker-compose.yml build franka-vr >/dev/null 2>&1"
check "franka-vr:latest has no franka_spine_msgs (v3.4.0 predates it)" \
  "! docker run --rm registry.localhost/labs/franka-vr:latest bash -lc 'source /workspace/franka_ros2_src/install/setup.bash && ros2 pkg prefix franka_spine_msgs' >/dev/null 2>&1"
check "control-source-mux:latest builds" \
  "docker compose -f services/actuators/control-source-mux/docker-compose.yml build control-source-mux >/dev/null 2>&1"
check "controller-coordinator:latest builds" \
  "docker compose -f services/actuators/controller-coordinator/docker-compose.yml build controller-coordinator >/dev/null 2>&1"

echo "--- 6. the fr3_droid compose project still resolves ---"
check "fr3_droid compose config" \
  "(cd deployments/fr3_droid && docker compose --profile robot --profile teleop --profile cameras config >/dev/null)"

echo "--- 7. container names do not collide with fr3_mobile_duo ---"
check "no shared container_name between the two deployments" \
  "! comm -12 \
      <(grep -o 'container_name: [a-z0-9-]*' deployments/fr3_droid/docker-compose.yml | sort -u) \
      <(grep -o 'container_name: [a-z0-9-]*' deployments/fr3_mobile_duo/docker-compose.yml | sort -u) \
    | grep -q ."

echo "--- 8. the behavioural fr3_droid smoke run has been recorded ---"
# Task 19 Step 3 writes .fr3_droid_smoke. Static checks cannot prove the arm still
# follows a grip; this makes the human run non-optional at the phase-2 gate.
if [ "${SKIP_SMOKE_GATE:-0}" = "1" ]; then
  echo "SKIP behavioural smoke gate (SKIP_SMOKE_GATE=1) -- report-only run"
elif [ ! -f .fr3_droid_smoke ]; then
  echo "FAIL .fr3_droid_smoke missing -- run Task 19 Step 3 and record the result"
  fail=1
elif grep -q "^result: PASS" .fr3_droid_smoke; then
  echo "OK   behavioural smoke: PASS ($(grep '^date:' .fr3_droid_smoke))"
elif grep -q "^result: SKIPPED" .fr3_droid_smoke; then
  echo "FAIL behavioural smoke was SKIPPED -- no FR3/sim was available."
  echo "     This is an ACCEPTED RISK, not a pass. Someone must sign it off and the"
  echo "     run must be listed as blocking in docs/mobile-fr3-duo-robot-day.md Stage 0."
  fail=1
else
  echo "FAIL .fr3_droid_smoke has no recognised result: line"
  fail=1
fi

exit ${fail}
