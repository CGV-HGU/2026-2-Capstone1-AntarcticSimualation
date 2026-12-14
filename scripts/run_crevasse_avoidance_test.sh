#!/usr/bin/env bash
# Reproducible visual demonstration: approach one known crevasse, brake,
# reverse 5 m, trial a fixed 30 degree side heading, and use early
# re-detection to switch to the opposite 60 degree heading.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export CREVASSE_AVOIDANCE_TEST=1
export CREVASSE_AVOIDANCE_AUTO_EXIT=1
run_id="$(date +%Y%m%d_%H%M%S)"
run_dir="${script_dir}/../outputs/crevasse_avoidance/${run_id}"
mkdir -p "${run_dir}"
export CREVASSE_AVOIDANCE_LOG_DIR="${run_dir}"

status=0
"${script_dir}/run_tile_stream.sh" "$@" || status=$?

if [[ -f "${run_dir}/trajectory.csv" && -f "${run_dir}/events.json" ]]; then
    MPLCONFIGDIR="${run_dir}/.matplotlib" python3 "${script_dir}/plot_crevasse_avoidance_run.py" \
        "${run_dir}" \
        --zones "${script_dir}/../assets/ROS_terrain/tile_stream_crevasse_danger_zones.json" || status=$?
fi
printf 'Crevasse avoidance artifacts: %s\n' "${run_dir}"
exit "${status}"
