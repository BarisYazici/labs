#!/bin/bash

set -eo pipefail

source /usr/local/lib/labs-entrypoint.sh
labs_source_ros

# For debugging
# sleep infinity

uv run src/main.py
