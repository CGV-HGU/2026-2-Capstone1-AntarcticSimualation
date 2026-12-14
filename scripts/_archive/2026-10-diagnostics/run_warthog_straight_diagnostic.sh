#!/usr/bin/env bash
# Direct drivetrain check: no avoidance, no heading controller, no pivot.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export WARTHOG_STRAIGHT_DIAGNOSTIC=1
exec "${script_dir}/run_tile_stream.sh" "$@"
