####################################################################################################
# franka-spine: upstream franka_spine_server in a thin container.
#
# The spine is NOT ros2_control -- franka_spine_server is a pure-Python node wrapping an HTTPS
# REST API on the mobile base. It ships inside franka_ros2 at the jazzy pin, so this image only
# needs the prebuilt workspace plus an entrypoint.
#
# NOTE: SpineApiClient sets session.verify = False (upstream). The spine link is unauthenticated
# and unverified -- keep it on the robot's private network.
####################################################################################################
ARG FRANKA_ROS2_IMAGE=registry.localhost/labs/franka-ros2:jazzy-73a1501
FROM ${FRANKA_ROS2_IMAGE} AS deps
SHELL ["/bin/bash", "-c"]
WORKDIR /workspace

####################################################################################################
FROM deps AS dev
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    curl iputils-ping && apt-get clean && rm -rf /var/lib/apt/lists/*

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
    de.franka.image.title="Franka Spine" \
    de.franka.image.version=$BUILD_VERSION \
    de.franka.service.name="franka-spine"
CMD ["./entrypoint.sh"]

####################################################################################################
FROM deps AS prod
COPY entrypoint.sh entrypoint.sh
RUN chmod +x entrypoint.sh
LABEL de.franka.image.title="Franka Spine" de.franka.service.name="franka-spine"
CMD ["./entrypoint.sh"]
