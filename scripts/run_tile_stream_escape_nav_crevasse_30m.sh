#!/usr/bin/env bash
# ESCAPE-Nav negative-obstacle check.
#
# Spawn on the low-slope x0011_y0001 tile (about 10.5 km east of the map
# origin).  Its collision mesh has an interior crevasse wall at local
# y=316.4--357.6 m and x=94.0--213.5 m.  Start on its x-centreline, 30 m
# south of the near rim, facing north.  The
# invoked launcher retains its normal start-relative 2 km goal, ROS topics,
# depth-to-pointcloud adapter, tile streaming, and floating-origin policy.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Explicit defaults make this experiment reproducible without changing the
# ordinary ESCAPE-Nav 2 km launcher.  The initial floating-origin tile is
# x0011_y0001, whose global origin is (10000, 0) m.
export TILE_STREAM_SPAWN_GLOBAL_X="${TILE_STREAM_SPAWN_GLOBAL_X:-10150.0}"
export TILE_STREAM_SPAWN_GLOBAL_Y="${TILE_STREAM_SPAWN_GLOBAL_Y:-286.4}"
export TILE_STREAM_SPAWN_YAW_DEGREES="${TILE_STREAM_SPAWN_YAW_DEGREES:-90.0}"
# Inherit the common 2.00 m/s ESCAPE-Nav cap from the launcher.  This remains
# below Warthog's 4 m/s manual simulator cap.

echo "ESCAPE-Nav crevasse test: spawn global=(${TILE_STREAM_SPAWN_GLOBAL_X}, ${TILE_STREAM_SPAWN_GLOBAL_Y}), yaw=${TILE_STREAM_SPAWN_YAW_DEGREES} deg"
echo "Goal is unchanged: 2 km forward in the start-relative localization frame."

exec "${script_dir}/run_tile_stream_escape_nav_2km.sh" "$@"
