#!/usr/bin/env bash
# Short visual regression scenario for the first raycast candidate observed on
# the current eastbound route, near world XY=(16285, 4511).
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

export CREVASSE_LONG_RUN=1
export CREVASSE_ROUTE_FILE="${script_dir}/first_crevasse_avoidance_route.json"
exec "${script_dir}/run_crevasse_avoidance_test.sh" "$@"
