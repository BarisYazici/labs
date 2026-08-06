####################################################################################################
# Stage: deps
ARG UV_VERSION=0.8.22
FROM ghcr.io/astral-sh/uv:${UV_VERSION} as uv
FROM ros:jazzy-ros-base AS deps

COPY --from=uv /uv /usr/local/bin/uv

ENV PYTHONPATH="/opt/ros/jazzy/lib/python3.12/site-packages:${PYTHONPATH}"

# Set Python environment variable to flush logs
ENV PYTHONUNBUFFERED=1

# Install cyclone dds for ros2 and tuning performance
# https://www.stereolabs.com/docs/ros2/150_dds_and_network_tuning
RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-cv-bridge \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    git build-essential cmake python3-colcon-common-extensions \
    ros-jazzy-ament-cmake ros-jazzy-rosidl-default-generators \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace

# --- franka_spine_msgs (mobile-duo lift spine) --------------------------------------
# Interfaces-only package from the labs franka_ros2 jazzy pin. This image is shared
# between fr3_droid (no spine) and fr3_mobile_duo (spine); building it unconditionally
# keeps the two deployments on one image instead of forking data-collection the way
# franka-vr/franka-vr-mobile do. Same pin as services/actuators/franka-spine's base
# image (registry.localhost/labs/franka-ros2:jazzy-73a1501) and franka-vr-mobile's
# FRANKA_ROS2_VERSION build arg, so all three stay on the same franka_ros2 revision.
# See services/pipeline/data-collection/src/services/platform_ros.py's RosSpineClient,
# which imports franka_spine_msgs.srv lazily (not at module scope) precisely because
# it's absent from the vanilla-ROS layer above and only exists once this stage runs.
#
# This step needs NETWORK ACCESS to github.com. Set --build-arg WITH_SPINE_MSGS=0 to skip
# it and build the image offline / behind a firewall. The cost of skipping is exactly the
# spine: RosSpineClient's lazy import then fails, build_platform_service degrades to no
# spine client (GET /api/v1/platform reports the spine as unreachable instead of
# crash-looping the service) and every spine action 503s. fr3_droid declares no spine, so
# for it WITH_SPINE_MSGS=0 costs nothing; fr3_mobile_duo needs the default (=1).
ARG WITH_SPINE_MSGS=1
ARG FRANKA_ROS2_VERSION=73a1501d76efa2bc4bf09cb2af9c2b72c2c642da
# "tag" (branch/tag name) or "commit" (raw SHA); mirrors franka-vr.dockerfile.
ARG FRANKA_ROS2_REF_KIND=commit
ARG FRANKA_MSG_PACKAGES=franka_spine_msgs
SHELL ["/bin/bash", "-c"]
RUN if [ "${WITH_SPINE_MSGS}" != "1" ]; then \
      echo "WITH_SPINE_MSGS=${WITH_SPINE_MSGS}: skipping franka_spine_msgs; the spine client will degrade"; \
    elif [ "${FRANKA_ROS2_REF_KIND}" = "commit" ]; then \
      mkdir -p /workspace/franka_ros2_src && cd /workspace/franka_ros2_src && \
      git init -q && \
      git remote add origin https://github.com/frankarobotics/franka_ros2.git && \
      git fetch --depth 1 origin "${FRANKA_ROS2_VERSION}" && \
      git checkout -q FETCH_HEAD; \
    else \
      git clone --depth 1 -b ${FRANKA_ROS2_VERSION} \
        https://github.com/frankarobotics/franka_ros2.git /workspace/franka_ros2_src; \
    fi && \
    if [ "${WITH_SPINE_MSGS}" = "1" ]; then \
      source /opt/ros/jazzy/setup.bash && \
      cd /workspace/franka_ros2_src && colcon build --packages-up-to ${FRANKA_MSG_PACKAGES}; \
    fi

WORKDIR /workspace

####################################################################################################
# Stage: dev
FROM deps AS dev

RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends curl iputils-ping vim-tiny wget \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace

ENV PYTHONPATH="/opt/ros/jazzy/lib/python3.12/site-packages:${PYTHONPATH}"

# Copy the necessary files
COPY pyproject.toml pyproject.toml
COPY uv.lock uv.lock

# Install the project's dependencies using the lockfile and settings
RUN --mount=type=cache,target=/root/.cache/uv \
    --mount=type=bind,source=uv.lock,target=uv.lock \
    --mount=type=bind,source=pyproject.toml,target=pyproject.toml \
    uv sync --frozen

COPY src src
COPY entrypoint.sh entrypoint.sh

# Add envs and labels at the end to avoid invalidating the docker cache earlier
ARG BUILD_CREATED
ARG BUILD_TARGET
ARG BUILD_VERSION
ARG GIT_COMMIT
LABEL \
    de.franka.image.build-target=$BUILD_TARGET \
    de.franka.image.created=$BUILD_CREATED \
    de.franka.image.git-commit=$GIT_COMMIT \
    de.franka.image.title="Data Collection" \
    de.franka.image.version=$BUILD_VERSION \
    de.franka.service.name="data-collection"
ENV BUILD_CREATED=$BUILD_CREATED
ENV BUILD_TARGET=$BUILD_TARGET
ENV BUILD_VERSION=$BUILD_VERSION
ENV GIT_COMMIT=$GIT_COMMIT

ENV PYTHONPATH="/workspace/src"
CMD ["./entrypoint.sh"]

####################################################################################################
# Stage: prod
# https://github.com/astral-sh/uv-docker-example/blob/main/Dockerfile
FROM deps AS prod

# Only for debugging
RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends curl iputils-ping vim-tiny wget \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace

# Enable bytecode compilation
ENV UV_COMPILE_BYTECODE=1

# Copy from the cache instead of linking since it's a mounted volume
# ENV UV_LINK_MODE=copy

# Copy the necessary files
COPY uv.lock uv.lock
COPY pyproject.toml pyproject.toml

# Install the project's dependencies using the lockfile and settings
RUN --mount=type=cache,target=/root/.cache/uv \
    --mount=type=bind,source=uv.lock,target=uv.lock \
    --mount=type=bind,source=pyproject.toml,target=pyproject.toml \
    uv sync --frozen --no-install-project --no-dev

COPY src src

RUN --mount=type=cache,target=/root/.cache/uv \
    uv sync --frozen --no-dev

COPY entrypoint.sh entrypoint.sh

# Add envs and labels at the end to avoid invalidating the docker cache earlier
ARG BUILD_CREATED
ARG BUILD_TARGET
ARG BUILD_VERSION
ARG GIT_COMMIT
LABEL \
    de.franka.image.build-target=$BUILD_TARGET \
    de.franka.image.created=$BUILD_CREATED \
    de.franka.image.git-commit=$GIT_COMMIT \
    de.franka.image.title="Data Collection" \
    de.franka.image.version=$BUILD_VERSION \
    de.franka.service.name="data-collection"
ENV BUILD_CREATED=$BUILD_CREATED
ENV BUILD_TARGET=$BUILD_TARGET
ENV BUILD_VERSION=$BUILD_VERSION
ENV GIT_COMMIT=$GIT_COMMIT

ENV PYTHONPATH="/workspace/src"
CMD ["./entrypoint.sh"]
