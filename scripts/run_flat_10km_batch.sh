#!/usr/bin/env bash
# Ten deterministic 10 km repetitions over one collision-mesh screened corridor.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd "${script_dir}/.." && pwd)"
isaac_root="${1:-${ISAAC_SIM_ROOT:-}}"
runs="${2:-10}"
if [[ -z "${isaac_root}" || ! -x "${isaac_root}/python.sh" ]]; then
    echo "Usage: $0 /absolute/path/to/isaac-sim [run-count]" >&2
    exit 2
fi
if ! [[ "${runs}" =~ ^[1-9][0-9]*$ ]]; then
    echo "run-count must be a positive integer" >&2
    exit 2
fi

batch_id="$(date +%Y%m%d_%H%M%S)"
batch_dir="${project_root}/outputs/flat_10km_batch/${batch_id}"
route_file="${batch_dir}/scenario_route.json"
mkdir -p "${batch_dir}"

echo "Selecting a 10 km low-slope, crevasse-clear test corridor..."
# The selector needs only USD's CPU reader.  Loading a full SimulationApp
# would make the offline asset check contend with rendering/physics resources.
usd_libs_dir="$(find "${isaac_root}/extscache" -maxdepth 1 -type d -name 'omni.usd.libs-*.lx64.r.cp311' -print -quit)"
if [[ -z "${usd_libs_dir}" ]]; then
    echo "Isaac USD Python libraries not found under ${isaac_root}/extscache" >&2
    exit 2
fi
export PYTHONPATH="${usd_libs_dir}${PYTHONPATH:+:${PYTHONPATH}}"
export LD_LIBRARY_PATH="${usd_libs_dir}/bin${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
"${isaac_root}/python.sh" -u "${script_dir}/select_flat_10km_scenario.py" \
    --tile-root "${project_root}/tile_stream_50km" \
    --output "${route_file}" \
    --auto-start-tile-y
unset PYTHONPATH
unset LD_LIBRARY_PATH

read -r start_x start_y < <(python3 -c \
    'import json,sys; d=json.load(open(sys.argv[1])); print(d["start_x"], d["start_y"])' \
    "${route_file}")

for run_index in $(seq 1 "${runs}"); do
    run_name="run_$(printf '%02d' "${run_index}")"
    run_dir="${batch_dir}/${run_name}"
    mkdir -p "${run_dir}"
    echo "[${run_index}/${runs}] 10 km scenario -> ${run_dir}"
    set +e
    env \
        ISAAC_CHRONO_MODE=1 \
        SENSOR_TF_ENABLED=0 \
        WHEEL_STATUS_ENABLED=0 \
        CREVASSE_DETECTOR_ENABLED=0 \
        CREVASSE_AVOIDANCE_TEST=1 \
        CREVASSE_LONG_RUN=1 \
        CREVASSE_AVOIDANCE_AUTO_EXIT=1 \
        CREVASSE_ROUTE_FILE="${route_file}" \
        CREVASSE_AVOIDANCE_LOG_DIR="${run_dir}" \
        TILE_STREAM_SPAWN_GLOBAL_X="${start_x}" \
        TILE_STREAM_SPAWN_GLOBAL_Y="${start_y}" \
        SCENARIO_EVALUATION=1 \
        SCENARIO_MAX_DURATION_S=9000 \
        SCENARIO_STALL_WINDOW_S=300 \
        SCENARIO_MIN_PROGRESS_M=10 \
        "${script_dir}/run_tile_stream.sh" "${isaac_root}" \
        >"${run_dir}/isaac.log" 2>&1
    launch_status=$?
    set -e
    printf '%s\n' "${launch_status}" >"${run_dir}/process_exit_code.txt"
    if [[ -f "${run_dir}/trajectory.csv" && -f "${run_dir}/events.json" ]]; then
        MPLCONFIGDIR="${run_dir}/.matplotlib" python3 "${script_dir}/plot_crevasse_avoidance_run.py" "${run_dir}" \
            >"${run_dir}/plot.log" 2>&1 || true
    fi
done

MPLCONFIGDIR="${batch_dir}/.matplotlib" python3 "${script_dir}/summarize_10km_scenario_batch.py" "${batch_dir}"
printf '10 km scenario batch artifacts: %s\n' "${batch_dir}"
