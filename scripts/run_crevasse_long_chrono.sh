#!/usr/bin/env bash
# 10 km sensor-only autonomous traversal: no viewport or ROS image traffic.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export CREVASSE_LONG_RUN=1
export ISAAC_CHRONO_MODE=1
export SENSOR_TF_ENABLED=0
export WHEEL_STATUS_ENABLED=0
exec "${script_dir}/run_crevasse_avoidance_test.sh" "$@"
