#!/bin/bash
# labs shared entrypoint library. SOURCE this, do not execute:
#   source /usr/local/lib/labs-entrypoint.sh
# Functions: labs_tune_dds, labs_source_ros, labs_echo_ros_env, labs_install_config

LABS_ROS_DISTRO="${ROS_DISTRO:-jazzy}"

# Tune the kernel for large DDS messages (images/pointclouds over CycloneDDS).
labs_tune_dds() {
    sudo sysctl -w net.core.rmem_max=2147483647
    sudo sysctl -w net.ipv4.ipfrag_high_thresh=134217728
    sudo sysctl -w net.ipv4.ipfrag_time=3
}

# Source the ROS environment and persist it for interactive shells.
labs_source_ros() {
    source "/opt/ros/${LABS_ROS_DISTRO}/setup.bash"
    echo "source /opt/ros/${LABS_ROS_DISTRO}/setup.bash" >>~/.bashrc
}

# Print the selected RMW/domain and echo RMW on future interactive shells.
labs_echo_ros_env() {
    echo "ROS_DOMAIN_ID: ${ROS_DOMAIN_ID:-<unset>}"
    echo "RMW_IMPLEMENTATION: ${RMW_IMPLEMENTATION:-<unset>}"
    echo "echo RMW_IMPLEMENTATION: \$RMW_IMPLEMENTATION" >>~/.bashrc
}

# Copy a mounted config_*.yml into a package share dir (yml -> yaml) so ros2
# launch can find it. Usage: labs_install_config <src.yml> <dest.yaml>
labs_install_config() {
    local src="$1" dest="$2"
    mkdir -p "$(dirname "$dest")"
    cp "$src" "$dest"
}
