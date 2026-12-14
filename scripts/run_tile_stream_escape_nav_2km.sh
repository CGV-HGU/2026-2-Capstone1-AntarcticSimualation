#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd "${script_dir}/.." && pwd)"
isaac_root="${1:-${ISAAC_SIM_ROOT:-}}"
go2_ws="${2:-${GO2_WS_ANTARCTICA:-${project_root}/external/go2_ws_antarctica}}"
if [[ -z "${isaac_root}" ]]; then
    echo "Usage: $0 /path/to/isaac-sim [/path/to/go2_ws_antarctica] [navigator args...]" >&2
    exit 2
fi
if [[ "$#" -ge 2 ]]; then
    shift 2
elif [[ "$#" -eq 1 ]]; then
    shift 1
fi
if [[ ! -f "${go2_ws}/scratch/go2_autonomous_navigator.py" ]]; then
    echo "ESCAPE-Nav navigator is missing: ${go2_ws}/scratch/go2_autonomous_navigator.py" >&2
    exit 2
fi

set +u
source /opt/ros/jazzy/setup.bash
set -u
export ROS_DISTRO=jazzy
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOG_DIR="${project_root}/outputs/escape_nav_tile_stream/ros_logs"
export ESCAPE_NAV_EXP_ROOT="${project_root}/outputs/escape_nav_tile_stream"
export ESCAPE_NAV_GOALS_YAML="${project_root}/config/escape_nav_warthog_2km_goals.yaml"
export TILE_STREAM_SPAWN_GLOBAL_X="${TILE_STREAM_SPAWN_GLOBAL_X:-14500.0}"
export TILE_STREAM_SPAWN_GLOBAL_Y="${TILE_STREAM_SPAWN_GLOBAL_Y:-4500.0}"
export TILE_STREAM_SPAWN_YAW_DEGREES="${TILE_STREAM_SPAWN_YAW_DEGREES:-0.0}"
# Standard ESCAPE-Nav cap: four times the original 0.50 m/s benchmark.
# Individual experiments may still override this explicitly from the shell.
export ESCAPE_NAV_MAX_VX="${ESCAPE_NAV_MAX_VX:-2.00}"
mkdir -p "${ROS_LOG_DIR}"

adapter_pid=""
audit_pid=""
simulator_pid=""
cleanup() {
    local status=$?
    trap - EXIT INT TERM
    [[ -z "${simulator_pid}" ]] || kill "${simulator_pid}" 2>/dev/null || true
    [[ -z "${adapter_pid}" ]] || kill "${adapter_pid}" 2>/dev/null || true
    [[ -z "${audit_pid}" ]] || kill "${audit_pid}" 2>/dev/null || true
    wait "${simulator_pid}" "${adapter_pid}" "${audit_pid}" 2>/dev/null || true
    exit "${status}"
}
trap cleanup EXIT INT TERM

python3 "${script_dir}/escape_nav_sensor_adapter.py" &
adapter_pid=$!
python3 "${script_dir}/escape_nav_cmd_vel_audit.py" &
audit_pid=$!

bridge_jazzy_root="${isaac_root}/exts/isaacsim.ros2.bridge/jazzy"
isaac_ld_library_path="${LD_LIBRARY_PATH:-}"
if [[ -d "${bridge_jazzy_root}/lib" ]]; then
    isaac_ld_library_path="${bridge_jazzy_root}/lib${isaac_ld_library_path:+:${isaac_ld_library_path}}"
fi
env -u PYTHONPATH \
    -u CREVASSE_AVOIDANCE_TEST \
    -u CREVASSE_LONG_RUN \
    -u CREVASSE_ROUTE_FILE \
    -u CREVASSE_SLOPE_ROUTE_FILE \
    -u SCENARIO_EVALUATION \
    -u WARTHOG_PIVOT_DIAGNOSTIC \
    -u WARTHOG_STRAIGHT_DIAGNOSTIC \
    LD_LIBRARY_PATH="${isaac_ld_library_path}" \
    ROS_LOG_DIR="${ROS_LOG_DIR}" \
    "${isaac_root}/python.sh" "${script_dir}/tile_stream_escape_nav.py" &
simulator_pid=$!

echo "Waiting for tile-stream ESCAPE-Nav localization (up to 180 seconds)..."
localization_ready=0
for _ in $(seq 1 180); do
    if ros2 topic list 2>/dev/null | grep -Fxq "/localization_pose"; then
        localization_ready=1
        break
    fi
    if ! kill -0 "${simulator_pid}" 2>/dev/null; then
        echo "Isaac Sim exited before publishing localization." >&2
        exit 1
    fi
    sleep 1
done
if [[ "${localization_ready}" != "1" ]]; then
    echo "Timed out waiting for localization." >&2
    exit 1
fi

echo "Starting no-VLM ESCAPE-Nav: relative goal=(2000 m, 0 m), max_vx=${ESCAPE_NAV_MAX_VX} m/s."
python3 "${script_dir}/run_escape_nav_scratch.py" \
    --go2-ws "${go2_ws}" \
    --no-vlm \
    --mode ours --goal 1 --max-vx "${ESCAPE_NAV_MAX_VX}" --max-wz 0.35 \
    --timeout 10000 --tolerance 2.0 "$@"
