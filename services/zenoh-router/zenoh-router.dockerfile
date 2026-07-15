####################################################################################################
# zenoh-router: the rmw_zenoh discovery/transport router for all labs ROS 2 services.
# Replaces CycloneDDS multicast discovery. One router per deployment (host network).
####################################################################################################
ARG ROS_DISTRIBUTION=jazzy
FROM ros:${ROS_DISTRIBUTION}-ros-base
ARG ROS_DISTRIBUTION
ENV PYTHONUNBUFFERED=1
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-${ROS_DISTRIBUTION}-rmw-zenoh-cpp \
    && apt-get clean && rm -rf /var/lib/apt/lists/*
ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp
STOPSIGNAL SIGINT
CMD ["bash", "-lc", "source /opt/ros/${ROS_DISTRIBUTION}/setup.bash && exec ros2 run rmw_zenoh_cpp rmw_zenohd"]
