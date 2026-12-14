#!/usr/bin/env bash
# Record the actual Isaac ROS2 sensor stream across one floating-origin shift.
# ROS Jazzy's setup file probes optional variables, so nounset can only be
# enabled after sourcing it.
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd "${script_dir}/.." && pwd)"
isaac_root="${1:-${ISAAC_SIM_ROOT:-}}"
if [[ $# -gt 0 ]]; then shift; fi
if [[ -z "${isaac_root}" || ! -x "${isaac_root}/python.sh" ]]; then
    echo "Usage: $0 /absolute/path/to/isaac-sim" >&2
    exit 2
fi

# rosbag2 is a system ROS (Python 3.12) process; Isaac is launched separately
# through run_tile_stream.sh with its packaged ROS bridge libraries.
source /opt/ros/jazzy/setup.bash
set -u
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

run_id="$(date +%Y%m%d_%H%M%S)"
output_dir="${project_dir}/outputs/origin_shift_rosbag/${run_id}"
bag_dir="${output_dir}/sensor_stream.mcap"
mkdir -p "${output_dir}"

recorder_pid=""
cleanup() {
    if [[ -n "${recorder_pid}" ]] && kill -0 "${recorder_pid}" 2>/dev/null; then
        # Background jobs inherit ignored SIGINT from non-interactive bash on
        # this system.  SIGTERM is handled by rosbag2 as a graceful stop and
        # reliably writes MCAP metadata before the continuity analysis starts.
        kill -TERM "${recorder_pid}" 2>/dev/null || true
        wait "${recorder_pid}" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

echo "Recording actual Isaac ROS2 sensor messages to: ${bag_dir}"
ros2 bag record --use-sim-time --storage mcap --output "${bag_dir}" \
    --disable-keyboard-controls --max-cache-size 0 \
    --topics /clock /camera/color/image_raw /camera/color/camera_info \
             /camera/depth/image_raw /camera/depth/camera_info /imu/data \
             /joint_states /tf /tf_static \
    >"${output_dir}/rosbag_record.log" 2>&1 &
recorder_pid="$!"

# Give the recorder a moment to create its subscriptions before Isaac starts.
sleep 1
export SENSOR_TF_ENABLED=1
export WHEEL_STATUS_ENABLED=0
export CREVASSE_DETECTOR_ENABLED=0
export WARTHOG_STRAIGHT_DIAGNOSTIC=1
export WARTHOG_STRAIGHT_DISTANCE_M=40
export TILE_STREAM_SPAWN_GLOBAL_X="${ORIGIN_SHIFT_AUDIT_SPAWN_GLOBAL_X:-16250}"
export TILE_STREAM_SPAWN_GLOBAL_Y="${ORIGIN_SHIFT_AUDIT_SPAWN_GLOBAL_Y:-4050}"
export FLOATING_ORIGIN_REBASE_TRIGGER_M="${ORIGIN_SHIFT_AUDIT_REBASE_TRIGGER_M:-259}"
export FLOATING_ORIGIN_REBASE_GRID_M="${ORIGIN_SHIFT_AUDIT_REBASE_GRID_M:-250}"
export ORIGIN_SHIFT_RECORD_DURATION_S=65
unset ORIGIN_SHIFT_FRAME_AUDIT

"${script_dir}/run_tile_stream.sh" "${isaac_root}" "$@" \
    >"${output_dir}/isaac.log" 2>&1 || true

cleanup
recorder_pid=""

python3 "${script_dir}/analyze_origin_shift_rosbag.py" "${bag_dir}" \
    >"${output_dir}/continuity_report.log" 2>&1
python3 "${script_dir}/export_rosbag_rgb_video.py" "${bag_dir}" \
    >"${output_dir}/rgb_video_export.log" 2>&1
echo "ROS2 synthetic-data audit complete: ${output_dir}"
