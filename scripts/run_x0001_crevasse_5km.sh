#!/usr/bin/env bash
# Five-kilometre map-free run from the gentle x0001_y0001 crevasse approach.
# The controller uses only goal bearing, five fixed ground rays and RGB-D
# obstacle gating; route waypoints and crevasse labels are not consulted.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export CREVASSE_LONG_RUN=1
export CREVASSE_ROUTE_FILE="${script_dir}/x0001_crevasse_5km_route.json"
exec "${script_dir}/run_crevasse_avoidance_test.sh" "$@"
