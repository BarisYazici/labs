####################################################################################################
# ros-py-base: shared base for the labs Python ROS 2 Jazzy services.
# Captures ros:jazzy-ros-base + uv + the common CycloneDDS/rosbag2-mcap apt set and
# ships the shared entrypoint library. Downstream images add their own dev/prod stages.
####################################################################################################
ARG UV_VERSION=0.8.22
FROM ghcr.io/astral-sh/uv:${UV_VERSION} AS uv
FROM ros:jazzy-ros-base

COPY --from=uv /uv /usr/local/bin/uv

# ROS Python site-packages on PYTHONPATH; unbuffered logs.
ENV PYTHONPATH="/opt/ros/jazzy/lib/python3.12/site-packages:${PYTHONPATH}"
ENV PYTHONUNBUFFERED=1

# CycloneDDS RMW + rosbag2/MCAP (shared by every pipeline service).
# https://www.stereolabs.com/docs/ros2/150_dds_and_network_tuning
RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-ros-base \
    ros-jazzy-ros2bag \
    ros-jazzy-rosbag2-transport \
    ros-jazzy-rosbag2-storage-mcap \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/*

# Shared entrypoint helper library (sourced, not executed).
COPY labs-entrypoint.sh /usr/local/lib/labs-entrypoint.sh
RUN chmod +x /usr/local/lib/labs-entrypoint.sh

WORKDIR /workspace
