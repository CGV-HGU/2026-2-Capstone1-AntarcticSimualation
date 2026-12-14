#!/usr/bin/env bash
# ROS Jazzy의 setup.bash는 아직 정의되지 않은 환경변수를 확인하므로,
# 해당 파일들을 source하기 전에는 `set -u`를 켜지 않는다.
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd "${script_dir}/.." && pwd)"

source /opt/ros/jazzy/setup.bash
source "${project_root}/rviz_overlay_ws/install/setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

exec rviz2 -d "${project_root}/rviz/rgb_depth_camera.rviz"
