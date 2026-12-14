#!/usr/bin/env bash
# Run an isolated Warthog-only physics experiment.  It never starts tiles,
# ROS, cameras, sensors, autonomy, or the main tile-stream runtime.
set -euo pipefail

ISAAC_SIM_ROOT=${1:?Usage: $0 /path/to/isaac-sim [baseline|finite_motor|diff_hold_20|diff_hold_50|diff_hold_100|diff_hold_50_stable|diff_hold_100_stable|diff_hold_1000_stable]}
MODE=${2:-baseline}
ROOT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

export WARTHOG_DIFF_EXPERIMENT_MODE="$MODE"
"$ISAAC_SIM_ROOT/python.sh" "$ROOT_DIR/scripts/warthog_diff_stability_experiment.py" --headless-check
