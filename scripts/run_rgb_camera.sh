#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
isaac_root="${1:-${ISAAC_SIM_ROOT:-}}"
if [[ "$#" -gt 0 ]]; then
    shift
fi

if [[ -z "${isaac_root}" ]]; then
    echo "Usage: $0 /absolute/path/to/isaac-sim" >&2
    echo "Alternatively, set ISAAC_SIM_ROOT." >&2
    exit 2
fi

if [[ ! -x "${isaac_root}/python.sh" ]]; then
    echo "Isaac Sim python.sh is missing or not executable: ${isaac_root}/python.sh" >&2
    exit 2
fi

if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
else
    echo "Warning: /opt/ros/jazzy/setup.bash was not found; using Isaac Sim's ROS libraries." >&2
fi

# Use the locally built RViz overlay plugin.  The apt Jazzy binary has a
# missing C++ symbol on this machine.
overlay_setup="${script_dir}/../rviz_overlay_ws/install/setup.bash"
if [[ -f "${overlay_setup}" ]]; then
    # shellcheck disable=SC1090
    source "${overlay_setup}"
fi

# ROS setup files legitimately inspect variables that may not exist yet.
set -u

export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

wheel_status_pid=""
sensor_tf_pid=""
crevasse_detector_pid=""
cleanup() {
    if [[ -n "${wheel_status_pid}" ]]; then
        kill "${wheel_status_pid}" 2>/dev/null || true
    fi
    if [[ -n "${sensor_tf_pid}" ]]; then
        kill "${sensor_tf_pid}" 2>/dev/null || true
    fi
    if [[ -n "${crevasse_detector_pid}" ]]; then
        kill "${crevasse_detector_pid}" 2>/dev/null || true
    fi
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
    python3 "${script_dir}/crevasse_detector.py" &
    crevasse_detector_pid="$!"
fi

# Ubuntu 24.04 ROS Jazzy uses Python 3.12, while Isaac Sim 5.1 embeds Python
# 3.11. Keep the system ROS environment for the helper nodes above, but run
# Isaac with its packaged Jazzy rclpy and shared libraries.
bridge_jazzy_root="${isaac_root}/exts/isaacsim.ros2.bridge/jazzy"
isaac_ld_library_path="${LD_LIBRARY_PATH:-}"
if [[ -d "${bridge_jazzy_root}/lib" ]]; then
    isaac_ld_library_path="${bridge_jazzy_root}/lib${isaac_ld_library_path:+:${isaac_ld_library_path}}"
fi

env -u PYTHONPATH \
    LD_LIBRARY_PATH="${isaac_ld_library_path}" \
    "${isaac_root}/python.sh" "${script_dir}/warthog_rgb_depth_ros2.py" "$@"
