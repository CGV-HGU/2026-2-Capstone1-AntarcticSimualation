#!/usr/bin/env bash
# Analyze the collision meshes, then launch the resulting low-slope route in
# the normal Isaac Sim GUI for visual debugging.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd "${script_dir}/.." && pwd)"
isaac_root="${1:-${ISAAC_SIM_ROOT:-}}"

if [[ -z "${isaac_root}" || ! -x "${isaac_root}/python.sh" ]]; then
    echo "Usage: $0 /absolute/path/to/isaac-sim" >&2
    exit 2
fi

route_dir="${project_root}/outputs/slope_routes"
route_file="${route_dir}/current_low_slope_route.json"
mkdir -p "${route_dir}"

# The planner only needs USD's CPU libraries, not a renderer/physics app.
# Add Isaac's USD extension explicitly so the analysis can run even while the
# GUI process owns the GPU.
usd_libs_dir="$(find "${isaac_root}/extscache" -maxdepth 1 -type d -name 'omni.usd.libs-*.lx64.r.cp311' -print -quit)"
if [[ -z "${usd_libs_dir}" ]]; then
    echo "Isaac USD Python libraries not found under ${isaac_root}/extscache" >&2
    exit 2
fi
export PYTHONPATH="${usd_libs_dir}${PYTHONPATH:+:${PYTHONPATH}}"
export LD_LIBRARY_PATH="${usd_libs_dir}/bin${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"

"${isaac_root}/python.sh" "${script_dir}/plan_low_slope_route.py" \
    --tile-root "${project_root}/tile_stream_50km" \
    --output "${route_file}" \
    --start 500 500 \
    --goal 9500 4858.898943540674 \
    --cell-size 50 \
    --max-slope 24

# Do not leak the standalone USD-loader paths into the full Isaac Sim launch.
unset PYTHONPATH
unset LD_LIBRARY_PATH

export CREVASSE_LONG_RUN=1
export CREVASSE_SLOPE_ROUTE_FILE="${route_file}"
exec "${script_dir}/run_crevasse_avoidance_test.sh" "${isaac_root}"
