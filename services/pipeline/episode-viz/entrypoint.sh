#!/bin/bash

set -eo pipefail

# For debugging
# sleep infinity

uv run python -m src.main
