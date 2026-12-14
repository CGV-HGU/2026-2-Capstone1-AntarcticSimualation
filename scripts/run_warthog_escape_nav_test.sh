#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd "${script_dir}/.." && pwd)"
isaac_root="${1:-${ISAAC_SIM_ROOT:-}}"
go2_ws="${2:-${GO2_WS_ANTARCTICA:-}}"
if [[ -z "${isaac_root}" || -z "${go2_ws}" ]]; then
    echo "Usage: $0 /absolute/path/to/isaac-sim /path/to/go2_ws_antarctica [navigator args...]" >&2
    exit 2
fi
shift 2 || true
if [[ ! -x "${isaac_root}/python.sh" ]]; then
    echo "Isaac Sim python.sh is missing: ${isaac_root}/python.sh" >&2
    exit 2
fi
if [[ ! -f "${go2_ws}/scratch/go2_autonomous_navigator.py" ]]; then
    echo "ESCAPE-Nav scratch navigator is missing: ${go2_ws}/scratch/go2_autonomous_navigator.py" >&2
    exit 2
fi

set +u
source /opt/ros/jazzy/setup.bash
set -u
export ROS_DISTRO=jazzy
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOG_DIR="${project_root}/outputs/escape_nav_warthog/ros_logs"
mkdir -p "${ROS_LOG_DIR}"

adapter_pid=""
audit_pid=""
simulator_pid=""
cleanup() {
    local status=$?
    trap - EXIT INT TERM
    if [[ -n "${simulator_pid}" ]]; then kill "${simulator_pid}" 2>/dev/null || true; fi
    if [[ -n "${adapter_pid}" ]]; then kill "${adapter_pid}" 2>/dev/null || true; fi
    if [[ -n "${audit_pid}" ]]; then kill "${audit_pid}" 2>/dev/null || true; fi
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
    LD_LIBRARY_PATH="${isaac_ld_library_path}" \
    ROS_LOG_DIR="${ROS_LOG_DIR}" \
    "${isaac_root}/python.sh" "${script_dir}/warthog_escape_nav_test.py" &
simulator_pid=$!

echo "Waiting for Isaac Sim /localization_pose (up to 120 seconds)..."
localization_ready=0
for _ in $(seq 1 120); do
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
    echo "Timed out waiting for the Warthog ESCAPE-Nav localization topic." >&2
    exit 1
fi
echo "Localization is live; starting ESCAPE-Nav scratch navigator."

python3 "${script_dir}/run_escape_nav_scratch.py" \
    --go2-ws "${go2_ws}" \
    --no-vlm \
    --mode ours --goal 1 --max-vx 0.30 --max-wz 0.35 --timeout 40 "$@"
