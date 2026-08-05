#!/usr/bin/env bash
# Assert that a franka-ros2 image contains everything the fr3_mobile_duo stack needs.
# Usage: ./verify_mobile_image.sh registry.localhost/labs/franka-ros2:jazzy-73a1501
#
# CROSS-PLAN CONTRACT: franka_ros2 @ 73a1501, franka_description @ 72baf5b.
# The libfranka-sim plan loads the SAME description commit into its Genesis scene.
set -euo pipefail
IMAGE="${1:?usage: verify_mobile_image.sh <image>}"

docker run --rm "${IMAGE}" bash -lc '
# NOTE: -u (nounset) deliberately omitted -- ros:jazzy setup.bash and its
# local_setup.sh reference unset internal vars (AMENT_TRACE_SETUP_FILES,
# AMENT_PYTHON_EXECUTABLE, ...) and are not nounset-safe. pipefail is kept.
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /workspace/src/install/setup.bash
fail=0
req_file() { if [ -f "$1" ]; then echo "OK   file $1"; else echo "FAIL file $1"; fail=1; fi; }
req_pkg()  { if ros2 pkg prefix "$1" >/dev/null 2>&1; then echo "OK   pkg  $1"; else echo "FAIL pkg  $1"; fail=1; fi; }
desc=$(ros2 pkg prefix franka_description)/share/franka_description

# 1. franka_ros2 pin
echo "franka_ros2 HEAD: $(cd /workspace/src/franka_ros2 && git rev-parse HEAD)"
(cd /workspace/src/franka_ros2 && git rev-parse HEAD | grep -q "^73a1501") \
  && echo "OK   franka_ros2 pin 73a1501" || { echo "FAIL franka_ros2 pin 73a1501"; fail=1; }

# 2. franka_description MUST be commit 72baf5b (NOT dependency.repos tag 2.8.1)
echo "franka_description HEAD: $(cd /workspace/src/franka_description && git rev-parse HEAD)"
(cd /workspace/src/franka_description && git rev-parse HEAD | grep -q "^72baf5b") \
  && echo "OK   franka_description pin 72baf5b" \
  || { echo "FAIL franka_description pin 72baf5b (see Step 3: FRANKA_DESCRIPTION_REF)"; fail=1; }

req_file "${desc}/robots/mobile_fr3_duo_v0_2/mobile_fr3_duo_v0_2.urdf.xacro"
req_file "${desc}/robots/mobile_fr3_duo_v0_2/mobile_fr3_duo_v0_2.xacro"
req_file "${desc}/robots/tmrv0_2/tmrv0_2.xacro"
# NOTE: at 72baf5b, robots/fr3v2/ ships fr3v2.urdf.xacro + fr3v2.srdf.xacro only --
# there is no bare fr3v2.xacro (unlike tmrv0_2 and mobile_fr3_duo_v0_2, which do
# ship a bare macro-only xacro alongside their .urdf.xacro). mobile_fr3_duo_v0_2.xacro
# never includes a per-arm-type file directly; it parameterizes robots/common/franka_robot.xacro
# via the robot_types arg instead. fr3v2.urdf.xacro is the real standalone-arm artifact.
req_file "${desc}/robots/fr3v2/fr3v2.urdf.xacro"

# FR3v2 vs FR3 kinematics: the spec ASSERTS they are identical. Make it EVIDENCE.
# Empty diff => the IK can use the vendored fr3 MJCF for both arms unchanged.
if (cd /workspace/src/franka_description && \
    diff <(git show 72baf5b:robots/fr3/kinematics.yaml) \
         <(git show 72baf5b:robots/fr3v2/kinematics.yaml)); then
  echo "OK   fr3 and fr3v2 kinematics.yaml are identical"
else
  echo "FAIL fr3v2 kinematics DIFFER from fr3 -- the shared fr3 MJCF IK is invalid"
  fail=1
fi
# NOTE: mobile_fr3_duo_v0_2.srdf.xacro is ABSENT at 72baf5b and is NOT required --
# we launch no self-collision node and never publish robot_description_semantic.

# 3. the spine joint + meshes the sim animates (cross-plan contract)
n=$(grep -c "franka_spine_vertical_joint" "${desc}/robots/mobile_fr3_duo_v0_2/mobile_fr3_duo_v0_2.xacro" || true)
[ "${n}" -ge 1 ] && echo "OK   franka_spine_vertical_joint (${n} hit(s))" \
  || { echo "FAIL franka_spine_vertical_joint missing -> wrong franka_description ref"; fail=1; }
[ -d "${desc}/meshes/accessories/franka_spine" ] && echo "OK   dir  spine meshes" \
  || { echo "FAIL dir  ${desc}/meshes/accessories/franka_spine"; fail=1; }

# 4. the robot_types default must be the fr3v2 flavour, not fr3v2_1
grep -q "fr3v2_1" "${desc}/robots/mobile_fr3_duo_v0_2/mobile_fr3_duo_v0_2.urdf.xacro" \
  && { echo "FAIL robot_types default mentions fr3v2_1 -> this is 2.8.1, not 72baf5b"; fail=1; } \
  || echo "OK   robot_types default has no fr3v2_1"

# 5. combined bringup URDF + hardware macros
req_file "$(ros2 pkg prefix franka_bringup)/share/franka_bringup/urdf/mobile_fr3_duo.urdf.xacro"
req_file "$(ros2 pkg prefix franka_hardware)/share/franka_hardware/ros2_control/tmrv0_2.ros2_control.xacro"
req_file "$(ros2 pkg prefix franka_hardware)/share/franka_hardware/ros2_control/franka_arm.ros2_control.xacro"

# 6. base + spine packages
req_pkg franka_mobile
req_pkg franka_spine_msgs
req_pkg franka_spine_server
req_pkg franka_robot_state_broadcaster
req_pkg franka_msgs

# 7. the swerve controller plugin is discoverable by pluginlib
grep -q "franka_mobile/SwerveDriveController" \
  "$(ros2 pkg prefix franka_mobile)/share/franka_mobile/controllers.xml" \
  && echo "OK   plugin franka_mobile/SwerveDriveController" \
  || { echo "FAIL plugin franka_mobile/SwerveDriveController"; fail=1; }

# 8. the MoveAbsolute action exists with the expected fields (position in METRES)
ros2 interface show franka_spine_msgs/action/MoveAbsolute
ros2 interface show franka_spine_msgs/action/MoveAbsolute | grep -q "float64 current_position" \
  && echo "OK   MoveAbsolute.feedback.current_position" \
  || { echo "FAIL MoveAbsolute.feedback.current_position"; fail=1; }

# 9. franka_spine_server can import its runtime deps
python3 -c "import requests" && echo "OK   python3 requests" || { echo "FAIL python3 requests"; fail=1; }

exit ${fail}
'
