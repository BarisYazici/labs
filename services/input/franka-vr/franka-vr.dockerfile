####################################################################################################
# franka-vr: DROID VR (Quest) teleop input for labs, ROS 2 Jazzy + Zenoh.
# Mirrors services/input/franka-gello but on Jazzy and with the ported DROID
# VRPolicy + the shared franka_ik package (QPIKSolver/TeleopMapper, installed
# below) + the vendored oculus_reader/droid controller subset (src/third_party).
#
# NOTE: the build context is services/ (the parent of input/ and libs/) so the
# shared services/libs/franka_ik package is reachable. See docker-compose.yml.
####################################################################################################
ARG UV_VERSION=0.8.22
FROM ghcr.io/astral-sh/uv:${UV_VERSION} AS uv
FROM ros:jazzy-ros-base AS deps
COPY --from=uv /uv /usr/local/bin/uv
ENV PYTHONUNBUFFERED=1
ARG FRANKA_ROS2_VERSION=v3.4.0
# "tag" (branch/tag name) or "commit" (raw SHA). Default keeps the v3.4.0 build identical.
ARG FRANKA_ROS2_REF_KIND=tag
# Message packages to build from franka_ros2. The mobile image adds franka_spine_msgs
# for the MoveAbsolute lift action.
ARG FRANKA_MSG_PACKAGES="franka_msgs"

# Both RMWs installed; selected at runtime via RMW_IMPLEMENTATION (compose env).
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-jazzy-rmw-zenoh-cpp ros-jazzy-rmw-cyclonedds-cpp android-tools-adb git build-essential cmake \
    python3-colcon-common-extensions \
    ros-jazzy-ament-cmake ros-jazzy-rosidl-default-generators \
    && apt-get clean && rm -rf /var/lib/apt/lists/*

# --- Python deps for the ported DROID teleop + modern-mujoco IK ----------------
# The IK is franka_ik.MujocoIKSolver/QPIKSolver (modern `mujoco`, py3.12-safe), NOT
# the 2022-era dm_robotics/dm_control stack (which has no py3.12 wheels). Lean set:
#   numpy<2 + scipy (droid.misc.transformations), mujoco (IK), pure-python-adb (Quest).
RUN uv pip install --system --break-system-packages \
    "numpy<2" scipy mujoco pure-python-adb websockets

WORKDIR /workspace
SHELL ["/bin/bash", "-c"]

# Build only franka_msgs (for FrankaRobotState) from the labs franka_ros2 version.
RUN if [ "${FRANKA_ROS2_REF_KIND}" = "commit" ]; then \
      mkdir -p /workspace/franka_ros2_src && cd /workspace/franka_ros2_src && \
      git init -q && \
      git remote add origin https://github.com/frankarobotics/franka_ros2.git && \
      git fetch --depth 1 origin "${FRANKA_ROS2_VERSION}" && \
      git checkout -q FETCH_HEAD; \
    else \
      git clone --depth 1 -b ${FRANKA_ROS2_VERSION} \
        https://github.com/frankarobotics/franka_ros2.git /workspace/franka_ros2_src; \
    fi && \
    source /opt/ros/jazzy/setup.bash && \
    cd /workspace/franka_ros2_src && colcon build --packages-up-to ${FRANKA_MSG_PACKAGES}

####################################################################################################
FROM deps AS dev
WORKDIR /workspace
# vendored droid subset + oculus_reader live on PYTHONPATH (not ament-installed)
ENV PYTHONPATH="/workspace/src/third_party/droid:/workspace/src/third_party/oculus_reader:${PYTHONPATH}"

# Shared IK as a proper installed package (no more bespoke in-package IK modules).
COPY libs/franka_ik /workspace/libs/franka_ik
RUN uv pip install --system --break-system-packages /workspace/libs/franka_ik

COPY input/franka-vr/package.xml input/franka-vr/setup.py input/franka-vr/setup.cfg ./
COPY input/franka-vr/resource resource
COPY input/franka-vr/src src
RUN source /opt/ros/jazzy/setup.bash && \
    source /workspace/franka_ros2_src/install/setup.bash && \
    colcon build --packages-select franka_vr

COPY input/franka-vr/entrypoint.sh entrypoint.sh
RUN chmod +x entrypoint.sh

ARG BUILD_VERSION
ARG GIT_COMMIT
LABEL de.franka.image.title="Franka VR" de.franka.service.name="franka-vr"
CMD ["./entrypoint.sh"]

####################################################################################################
# prod == dev: the dev stage carries no dev-only tooling, but the deployment build
# targets prod (BUILD_TARGET=prod) on every service, so the stage must exist.
FROM dev AS prod
