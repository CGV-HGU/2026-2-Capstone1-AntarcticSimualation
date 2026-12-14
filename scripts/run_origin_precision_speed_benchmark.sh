#!/usr/bin/env bash
# Quantitative A/B benchmark for fixed PhysX origin vs the native production
# floating-origin transaction.  No terrain tiles, ROS, cameras or route logic
# are loaded; this keeps the measured variable strictly physics precision.
set -euo pipefail

if [[ $# -ne 1 ]]; then
    echo "Usage: $0 /absolute/path/to/isaac-sim-standalone-5.1.0-linux-x86_64" >&2
    exit 64
fi

isaac_root=$1
python_sh="${isaac_root}/python.sh"
script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

if [[ ! -x "${python_sh}" ]]; then
    echo "Isaac Sim python.sh was not found or is not executable: ${python_sh}" >&2
    exit 66
fi

project_root=$(cd "${script_dir}/.." && pwd)
output_root="${project_root}/outputs/origin_precision_speed_benchmark"
run_id=$(date +%Y%m%d_%H%M%S)
output_dir="${output_root}/${run_id}"
mkdir -p "${output_dir}"

distances=${ORIGIN_PRECISION_DISTANCES_KM:-1,2,5,10,20}
repeats=${ORIGIN_PRECISION_REPEATS:-3}
command_speed=${ORIGIN_PRECISION_COMMAND_SPEED_MPS:-0.50}

IFS=',' read -r -a distance_list <<< "${distances}"
for distance_km in "${distance_list[@]}"; do
    for mode in fixed_origin floating_origin; do
        for ((repeat = 1; repeat <= repeats; ++repeat)); do
            trial_name="${mode}_${distance_km}km_r${repeat}"
            echo "[origin-precision] ${trial_name}"
            ORIGIN_PRECISION_SINGLE_MODE="${mode}" \
            ORIGIN_PRECISION_SINGLE_DISTANCE_KM="${distance_km}" \
            ORIGIN_PRECISION_SINGLE_REPETITION="${repeat}" \
            ORIGIN_PRECISION_OUTPUT_DIR="${output_dir}" \
            ORIGIN_PRECISION_COMMAND_SPEED_MPS="${command_speed}" \
            "${python_sh}" -u "${script_dir}/origin_precision_speed_benchmark.py" --headless-check \
                >"${output_dir}/${trial_name}.log" 2>&1
        done
    done
done

python3 "${script_dir}/summarize_origin_precision_speed_benchmark.py" "${output_dir}"
echo "[origin-precision] complete: ${output_dir}"
