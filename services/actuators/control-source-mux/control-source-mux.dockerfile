ARG UV_VERSION=0.8.22
FROM ghcr.io/astral-sh/uv:${UV_VERSION} AS uv
FROM ros:jazzy-ros-base AS base
COPY --from=uv /uv /usr/local/bin/uv
ARG FRANKA_ROS2_VERSION=v3.4.0

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    git python3-colcon-common-extensions ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-rmw-zenoh-cpp && \
    apt-get clean && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
SHELL ["/bin/bash", "-c"]

RUN git clone --depth 1 -b ${FRANKA_ROS2_VERSION} \
    https://github.com/frankarobotics/franka_ros2.git /workspace/franka_ros2_src && \
    source /opt/ros/jazzy/setup.bash && \
    cd /workspace/franka_ros2_src && colcon build --packages-select franka_msgs

COPY actuators/control-source-mux/package.xml \
     actuators/control-source-mux/setup.py \
     actuators/control-source-mux/setup.cfg ./
COPY actuators/control-source-mux/resource resource
COPY actuators/control-source-mux/src src
RUN source /opt/ros/jazzy/setup.bash && \
    source /workspace/franka_ros2_src/install/setup.bash && \
    colcon build --packages-select control_source_mux

COPY actuators/control-source-mux/config_control_source_mux.yml ./
COPY actuators/control-source-mux/entrypoint.sh ./
RUN chmod +x entrypoint.sh

ARG BUILD_VERSION
ARG GIT_COMMIT
LABEL de.franka.image.title="Control Source Mux" \
      de.franka.service.name="control-source-mux"
CMD ["./entrypoint.sh"]

FROM base AS dev
FROM dev AS prod
