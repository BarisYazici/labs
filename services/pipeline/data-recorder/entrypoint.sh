#!/bin/bash

# set -euo pipefail

source /usr/local/lib/labs-entrypoint.sh

# Tuning DDS for large messages
labs_tune_dds

labs_source_ros

# For debugging
# sleep infinity

uv run src/main.py --ros-args --log-level rmw_cyclonedds_cpp:=ERROR
