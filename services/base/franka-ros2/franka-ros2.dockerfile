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
# Empty => use the libfranka pinned by franka_ros2's dependency.repos (0.20.5).
ARG LIBFRANKA_VERSION=

# Both RMWs installed; selected at runtime via RMW_IMPLEMENTATION.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-${ROS_DISTRIBUTION}-rmw-zenoh-cpp ros-${ROS_DISTRIBUTION}-rmw-cyclonedds-cpp \
    python3-rosdep python3-vcstool git wget \
    build-essential cmake \
    && rosdep init || true \
    && apt-get clean && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
SHELL ["/bin/bash", "-c"]

# Clone franka_ros2 (v3.4.0) + vcs-import its blessed dependency set, then init submodules.
RUN mkdir -p /workspace/src && cd /workspace/src && \
    git clone --branch ${FRANKA_ROS2_VERSION} --depth 1 https://github.com/frankarobotics/franka_ros2.git && \
    vcs import . < franka_ros2/dependency.repos && \
    if [ -n "${LIBFRANKA_VERSION}" ]; then \
      cd libfranka && git fetch --tags origin && git checkout "${LIBFRANKA_VERSION}" && cd ..; \
    fi && \
    find . -name ".git" -type d -execdir git submodule update --init --recursive \;

# Real-time hardening patches against the pinned upstream (see patches/ for rationale):
#   0001: don't route libfranka logs through RCLCPP on the 1 kHz control thread.
#   0002: RealtimeBuffer RT hardening -- drop the 500 us polling sleep in
#         writeFromNonRT and use a priority-inheriting mutex (matters when
#         is_async=true puts franka_hardware's read() on a SCHED_FIFO thread).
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
