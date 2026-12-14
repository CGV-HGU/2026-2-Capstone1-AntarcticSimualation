#!/usr/bin/env bash
# Rendered RGB-camera recording of one controlled floating-origin transaction.
# This is an audit harness, not a normal autonomous-traversal launcher.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Keep the actual RGB/Depth/IMU ROS publishers alive, but do not launch RViz
# helper processes that are unrelated to the controlled straight-drive audit.
unset ISAAC_CHRONO_MODE
export SENSOR_TF_ENABLED=0
export WHEEL_STATUS_ENABLED=0
export CREVASSE_DETECTOR_ENABLED=0
export WARTHOG_STRAIGHT_DIAGNOSTIC=1
export WARTHOG_STRAIGHT_DISTANCE_M=40

# x0017_y0005 begins at local (250, 50).  The Warthog's actual heading makes
# local x advance at roughly 0.30 m/s, so x=259 m places the transaction near
# the centre of a 65 s RGB audit window.
export TILE_STREAM_SPAWN_GLOBAL_X=16250
export TILE_STREAM_SPAWN_GLOBAL_Y=4050
export FLOATING_ORIGIN_REBASE_TRIGGER_M=259
export FLOATING_ORIGIN_REBASE_GRID_M=250
unset ORIGIN_SHIFT_VIDEO_CAPTURE_ENABLED
export ORIGIN_SHIFT_FRAME_AUDIT=1
export ORIGIN_SHIFT_AUDIT_DURATION_S=65
export ORIGIN_SHIFT_AUDIT_SAMPLE_EVERY_STEPS=2

exec "${script_dir}/run_tile_stream.sh" "$@"
