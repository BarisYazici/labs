####################################################################################################
# franka-policy: remote ACT inference action source for labs, ROS 2 Jazzy.
# The inference analogue of franka-vr: same control topic, same IK, same watchdog
# discipline -- only the *source of the action* changes (a remote learned policy
# instead of the Quest). Installs the shared franka_ik package (QPIKSolver +
# TeleopMapper + the FR3 MJCF assets) as a proper pip package -- single source of
# truth shared with franka-vr, no more cross-service source COPY. Inference is
# REMOTE (websocket+msgpack to GPU_INFER_ENDPOINT) -- there is NO torch/lerobot
# in this image.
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

# Both RMWs installed; selected at runtime via RMW_IMPLEMENTATION (compose env).
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-jazzy-rmw-zenoh-cpp ros-jazzy-rmw-cyclonedds-cpp git build-essential cmake \
    python3-colcon-common-extensions \
    ros-jazzy-ament-cmake ros-jazzy-rosidl-default-generators \
    && apt-get clean && rm -rf /var/lib/apt/lists/*

# --- Client-side Python deps (inference is REMOTE; NO torch/lerobot here) -------
#   numpy<2 + scipy + mujoco: deps of the shared franka_ik package (installed below).
#   opencv-python-headless:    ZED RGB resize (1280x720 -> 480x640) + JPEG encode.
#   websockets + msgpack:      the websocket+msgpack TransportClient (adapter A).
# UV_HTTP_TIMEOUT raised (default 30s) so a slow pypi mirror doesn't abort the
# build mid-download; UV_CONCURRENT_DOWNLOADS lowered to ease a flaky link.
ENV UV_HTTP_TIMEOUT=300 UV_CONCURRENT_DOWNLOADS=4
RUN uv pip install --system --break-system-packages \
    "numpy<2" scipy mujoco opencv-python-headless websockets msgpack

WORKDIR /workspace
SHELL ["/bin/bash", "-c"]

# Build only franka_msgs (for FrankaRobotState) from the labs franka_ros2 version.
RUN git clone --depth 1 -b ${FRANKA_ROS2_VERSION} \
    https://github.com/frankarobotics/franka_ros2.git /workspace/franka_ros2_src && \
    source /opt/ros/jazzy/setup.bash && \
    cd /workspace/franka_ros2_src && colcon build --packages-select franka_msgs

####################################################################################################
FROM deps AS dev
WORKDIR /workspace

# Shared IK as a proper package (no more franka-vr source COPY / PYTHONPATH glue).
COPY libs/franka_ik /workspace/libs/franka_ik
COPY libs/robotiq_conventions /workspace/libs/robotiq_conventions
RUN uv pip install --system --break-system-packages \
    /workspace/libs/franka_ik \
    /workspace/libs/robotiq_conventions

COPY input/franka-policy/package.xml input/franka-policy/setup.py input/franka-policy/setup.cfg ./
COPY input/franka-policy/resource resource
COPY input/franka-policy/src src
RUN source /opt/ros/jazzy/setup.bash && \
    source /workspace/franka_ros2_src/install/setup.bash && \
    colcon build --packages-select franka_policy

COPY input/franka-policy/entrypoint.sh entrypoint.sh
RUN chmod +x entrypoint.sh

ARG BUILD_VERSION
ARG GIT_COMMIT
LABEL de.franka.image.title="Franka Policy" de.franka.service.name="franka-policy"
CMD ["./entrypoint.sh"]
