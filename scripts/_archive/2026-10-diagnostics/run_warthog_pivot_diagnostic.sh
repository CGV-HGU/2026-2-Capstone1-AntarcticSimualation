#!/usr/bin/env bash
# Controller-bypass drivetrain check on the same tile used by the first
# crevasse scenario.  It exits automatically after the direct 8 m run.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export WARTHOG_PIVOT_DIAGNOSTIC=1
exec "${script_dir}/run_tile_stream.sh" "$@"
