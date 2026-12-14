#!/usr/bin/env bash
# Visible 10 km autonomous traversal from tile x0015_y0005 to x0025_y0005.
# The normal Isaac Sim viewport remains available; the run closes after the
# goal is reached, a fall is detected, or the avoidance controller stops.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

export CREVASSE_LONG_RUN=1
export CREVASSE_ROUTE_FILE="${script_dir}/straight_10km_east_from_x0015_y0005.json"
exec "${script_dir}/run_crevasse_avoidance_test.sh" "$@"
