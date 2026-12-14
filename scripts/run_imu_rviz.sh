#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd "${script_dir}/.." && pwd)"

source /opt/ros/jazzy/setup.bash
source "${project_root}/rviz_overlay_ws/install/setup.bash"
exec rviz2 -d "${project_root}/rviz/imu_only.rviz"
