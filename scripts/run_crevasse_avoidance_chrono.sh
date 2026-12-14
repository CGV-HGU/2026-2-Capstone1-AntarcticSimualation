#!/usr/bin/env bash
# Fast, non-interactive version of the short crevasse-avoidance experiment.
# Physics and raycasts remain at 60 Hz; only viewport/camera/ROS work is removed.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ISAAC_CHRONO_MODE=1
export SENSOR_TF_ENABLED=0
export WHEEL_STATUS_ENABLED=0
exec "${script_dir}/run_crevasse_avoidance_test.sh" "$@"
