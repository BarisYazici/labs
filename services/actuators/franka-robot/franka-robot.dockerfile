####################################################################################################
# franka-robot: labs joint follower on top of the prebuilt franka_ros2 v3.4.0 workspace.
# The franka_ros2 stack (libfranka 0.20.5, FCI v10) is built once in registry.localhost/labs/
# franka-ros2:latest; here we only add + build the labs follower controllers against it.
####################################################################################################
ARG ROS_DISTRIBUTION=jazzy
# Which prebuilt franka_ros2 workspace to build the labs controllers against.
# Default = the v3.4.0 image fr3_droid uses. The fr3_mobile_duo stack overrides
# this to registry.localhost/labs/franka-ros2:jazzy-73a1501.
ARG FRANKA_ROS2_IMAGE=registry.localhost/labs/franka-ros2:latest
FROM ${FRANKA_ROS2_IMAGE} AS deps
ARG ROS_DISTRIBUTION

####################################################################################################
FROM deps AS dev
ARG ROS_DISTRIBUTION
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    curl iputils-ping vim-tiny wget && apt-get clean && rm -rf /var/lib/apt/lists/*

# labs follower controllers (first-party), built against the franka_ros2 above.
COPY src/franka_follower_controllers /workspace/src/franka_follower_controllers
RUN source /opt/ros/${ROS_DISTRIBUTION}/setup.bash && \
    source /workspace/src/install/setup.bash && \
    cd /workspace/src && \
    colcon build --symlink-install --packages-select franka_follower_controllers \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF -DBUILD_TESTING=OFF

COPY entrypoint.sh entrypoint.sh
RUN chmod +x entrypoint.sh

ARG BUILD_CREATED
ARG BUILD_TARGET
ARG BUILD_VERSION
ARG GIT_COMMIT
LABEL \
    de.franka.image.build-target=$BUILD_TARGET \
    de.franka.image.created=$BUILD_CREATED \
    de.franka.image.git-commit=$GIT_COMMIT \
    de.franka.image.title="Franka Robot Follower" \
    de.franka.image.version=$BUILD_VERSION \
    de.franka.service.name="franka-robot"
ENV BUILD_CREATED=$BUILD_CREATED \
    BUILD_TARGET=$BUILD_TARGET \
    BUILD_VERSION=$BUILD_VERSION \
    GIT_COMMIT=$GIT_COMMIT

CMD ["./entrypoint.sh"]

####################################################################################################
FROM deps AS prod
ARG ROS_DISTRIBUTION
COPY src/franka_follower_controllers /workspace/src/franka_follower_controllers
RUN source /opt/ros/${ROS_DISTRIBUTION}/setup.bash && \
    source /workspace/src/install/setup.bash && \
    cd /workspace/src && \
    colcon build --packages-select franka_follower_controllers \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF -DBUILD_TESTING=OFF

COPY entrypoint.sh entrypoint.sh
RUN chmod +x entrypoint.sh
LABEL de.franka.image.title="Franka Robot Follower" de.franka.service.name="franka-robot"
CMD ["./entrypoint.sh"]
