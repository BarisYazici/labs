####################################################################################################
# franka-ros2: prebuilt franka_ros2 v3.4.0 workspace (libfranka 0.20.5, FCI v10 compatible).
# franka_ros2 v3.4.0's dependency.repos pins the blessed set; 0.21.2 does NOT handshake with
# FR3 FCI v10. Override only after a robot system-image update:
#   docker build --build-arg LIBFRANKA_VERSION=0.21.2 ...
# Downstream images (franka-robot, later franka-vr/franka-policy) build FROM this and add their
# own controllers/nodes against /workspace/src/install.
####################################################################################################
ARG ROS_DISTRIBUTION=jazzy
FROM ros:${ROS_DISTRIBUTION}-ros-base
ARG ROS_DISTRIBUTION
ENV PYTHONUNBUFFERED=1

ARG FRANKA_ROS2_VERSION=v3.4.0
# How to resolve FRANKA_ROS2_VERSION: "tag" (branch or tag name, shallow clone -- the
# v3.4.0 path fr3_droid uses) or "commit" (raw SHA; git clone --branch cannot take one,
# so we init+fetch the single object instead). Default keeps the v3.4.0 build identical.
ARG FRANKA_ROS2_REF_KIND=tag
# Empty => use the libfranka pinned by franka_ros2's dependency.repos (0.20.5).
ARG LIBFRANKA_VERSION=
# CROSS-PLAN CONTRACT: the fr3_mobile_duo stack and the libfranka-sim Genesis scene must load
# the SAME franka_description. dependency.repos resolves tag 2.8.1; the mobile stack overrides
# to commit 72baf5b (jazzy branch), which has franka_spine_vertical_joint, the spine meshes, and
# a robot_types default of fr3v2 rather than fr3v2_1. Empty (default) = leave vcs import alone,
# so the v3.4.0 image fr3_droid consumes is byte-identical.
ARG FRANKA_DESCRIPTION_REF=

# Both RMWs installed; selected at runtime via RMW_IMPLEMENTATION.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-${ROS_DISTRIBUTION}-rmw-zenoh-cpp ros-${ROS_DISTRIBUTION}-rmw-cyclonedds-cpp \
    python3-rosdep python3-vcstool python3-requests git wget \
    build-essential cmake \
    && rosdep init || true \
    && apt-get clean && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
SHELL ["/bin/bash", "-c"]

# Clone franka_ros2 at the pinned ref + vcs-import its blessed dependency set, then init submodules.
# Note: "commit" mode needs a full 40-char SHA to fetch (GitHub's smart-HTTP upload-pack rejects
# abbreviated "want" SHAs, even though it will fetch any full, reachable non-tip commit SHA). If
# FRANKA_ROS2_VERSION is already a full SHA, use it as-is -- no network round trip. Only an
# abbreviated ref falls back to resolving via the GitHub API.
RUN mkdir -p /workspace/src && cd /workspace/src && \
    if [ "${FRANKA_ROS2_REF_KIND}" = "commit" ]; then \
      if [[ "${FRANKA_ROS2_VERSION}" =~ ^[0-9a-f]{40}$ ]]; then \
        FULL_SHA="${FRANKA_ROS2_VERSION}"; \
      else \
        FULL_SHA=$(python3 -c "import json,urllib.request; print(json.load(urllib.request.urlopen('https://api.github.com/repos/frankarobotics/franka_ros2/commits/${FRANKA_ROS2_VERSION}'))['sha'])"); \
      fi && \
      mkdir franka_ros2 && cd franka_ros2 && \
      git init -q && \
      git remote add origin https://github.com/frankarobotics/franka_ros2.git && \
      git fetch --depth 1 origin "${FULL_SHA}" && \
      git checkout -q FETCH_HEAD && \
      cd ..; \
    else \
      git clone --branch ${FRANKA_ROS2_VERSION} --depth 1 https://github.com/frankarobotics/franka_ros2.git; \
    fi && \
    vcs import . < franka_ros2/dependency.repos && \
    if [ -n "${FRANKA_DESCRIPTION_REF}" ]; then \
      cd franka_description && \
      if [[ "${FRANKA_DESCRIPTION_REF}" =~ ^[0-9a-f]{40}$ ]]; then \
        DESC_FULL_SHA="${FRANKA_DESCRIPTION_REF}"; \
      else \
        DESC_FULL_SHA=$(python3 -c "import json,urllib.request; print(json.load(urllib.request.urlopen('https://api.github.com/repos/frankarobotics/franka_description/commits/${FRANKA_DESCRIPTION_REF}'))['sha'])"); \
      fi && \
      git fetch --depth 1 origin "${DESC_FULL_SHA}" && \
      git checkout -q FETCH_HEAD && \
      cd ..; \
    fi && \
    if [ -n "${LIBFRANKA_VERSION}" ]; then \
      cd libfranka && git fetch --tags origin && git checkout "${LIBFRANKA_VERSION}" && cd ..; \
    fi && \
    find . -name ".git" -type d -execdir git submodule update --init --recursive \;

# Real-time hardening patches against the pinned upstream (see patches/ for rationale):
#   0001: don't route libfranka logs through RCLCPP on the 1 kHz control thread.
#   0002: RealtimeBuffer RT hardening -- drop the 500 us polling sleep in
#         writeFromNonRT and use a priority-inheriting mutex (matters when
#         is_async=true puts franka_hardware's read() on a SCHED_FIFO thread).
#   0003: franka_robot_state_broadcaster's FrankaRobotState scopes
#         measured_joint_state (and friends) to THIS component's own joints
#         instead of every revolute joint in the URDF -- upstream is only
#         correct for a single-hardware-component model (fr3_droid: exactly 7
#         fr3_jointN, so the filter is a no-op there). On the combined
#         fr3_mobile_duo URDF one controller_manager serves 15 revolute joints
#         (7 left + 7 right + rocker_arm_joint), so joint_names.size() exceeded
#         franka::RobotState::q's fixed 7 elements and the unfiltered
#         std::copy_n() read 8 doubles past the end of q/dq/tau_J/q_d/... --
#         each arm published the OTHER arm's joints as its own, with values
#         that look plausible at the ready pose. Found live during the
#         fr3_mobile_duo Phase-2 dual-arm gate (Task 20). The patch also throws
#         if the filter matches nothing, so an arm_prefix/robot_type that
#         disagrees with the URDF fails loudly instead of publishing empty
#         joint arrays.
# --check first so an upstream bump that invalidates a patch fails the build loudly.
COPY patches/ /workspace/patches/
RUN cd /workspace/src/franka_ros2 && \
    git apply --check /workspace/patches/*.patch && \
    git apply /workspace/patches/*.patch

# rosdep + build the franka_ros2 stack (skip the labs follower; built downstream).
RUN apt-get update && rosdep update && \
    rosdep install --from-paths /workspace/src --ignore-src -r -y && \
    source /opt/ros/${ROS_DISTRIBUTION}/setup.bash && \
    cd /workspace/src && \
    colcon build --symlink-install --packages-skip franka_follower_controllers \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF -DBUILD_TESTING=OFF && \
    rm -rf /var/lib/apt/lists/*
