#!/usr/bin/env bash
# Launch only the circular visual tile-streaming experiment. The normal launcher
# continues to use the original single-terrain scene.
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
isaac_root="${1:-${ISAAC_SIM_ROOT:-}}"
if [[ "$#" -gt 0 ]]; then
    shift
fi

if [[ -z "${isaac_root}" || ! -x "${isaac_root}/python.sh" ]]; then
    echo "Usage: $0 /absolute/path/to/isaac-sim" >&2
    exit 2
fi

if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
fi
overlay_setup="${script_dir}/../rviz_overlay_ws/install/setup.bash"
if [[ -f "${overlay_setup}" ]]; then
    # shellcheck disable=SC1090
    source "${overlay_setup}"
fi
set -u
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
# The project has moved directories during development and may retain Python
# bytecode compiled for an older runtime.  Keep Isaac's cache outside the
# source tree so every launch resolves the current controller source.
export PYTHONPYCACHEPREFIX="${PYTHONPYCACHEPREFIX:-/tmp/omniars_python_cache}"

wheel_status_pid=""
sensor_tf_pid=""
crevasse_detector_pid=""
cleanup() {
    [[ -z "${wheel_status_pid}" ]] || kill "${wheel_status_pid}" 2>/dev/null || true
    [[ -z "${sensor_tf_pid}" ]] || kill "${sensor_tf_pid}" 2>/dev/null || true
    [[ -z "${crevasse_detector_pid}" ]] || kill "${crevasse_detector_pid}" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

if [[ "${SENSOR_TF_ENABLED:-1}" == "1" ]]; then
    python3 "${script_dir}/static_sensor_tf.py" &
    sensor_tf_pid="$!"
fi
if [[ "${WHEEL_STATUS_ENABLED:-1}" == "1" ]]; then
    python3 "${script_dir}/wheel_status_rviz.py" &
    wheel_status_pid="$!"
fi
if [[ "${CREVASSE_DETECTOR_ENABLED:-1}" == "1" ]]; then
    # RViz's danger-zone marker and status overlay are published by this ROS
    # node.  Keep it with the normal tile-stream launcher, just as the RGB,
    # depth, IMU and wheel-state publishers are.
    python3 "${script_dir}/crevasse_detector.py" &
    crevasse_detector_pid="$!"
fi

# Ubuntu 24.04 ROS Jazzy uses Python 3.12 whereas Isaac Sim 5.1 embeds
# Python 3.11.  Use Isaac's packaged Jazzy shared libraries for the bridge;
# helper ROS nodes above continue using the system ROS environment.
bridge_jazzy_root="${isaac_root}/exts/isaacsim.ros2.bridge/jazzy"
isaac_ld_library_path="${LD_LIBRARY_PATH:-}"
if [[ -d "${bridge_jazzy_root}/lib" ]]; then
    isaac_ld_library_path="${bridge_jazzy_root}/lib${isaac_ld_library_path:+:${isaac_ld_library_path}}"
fi

env -u PYTHONPATH \
    LD_LIBRARY_PATH="${isaac_ld_library_path}" \
    "${isaac_root}/python.sh" "${script_dir}/tile_stream_warthog_ros2.py" "$@"
