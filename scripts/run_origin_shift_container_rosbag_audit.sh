#!/usr/bin/env bash
# Repeatable visual-continuity audit with a real streamed container in view.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# x0015_y0007 has a container mesh spanning approximately local
# X=4..245 m, Y=217..914 m.  This pose has the container approximately
# 115 m ahead, large enough to act as a reliable visual reference.  Container
# collision is disabled only for this image-continuity audit; it remains
# enabled in all normal streamed simulations.
export ORIGIN_SHIFT_AUDIT_SPAWN_GLOBAL_X=14180
export ORIGIN_SHIFT_AUDIT_SPAWN_GLOBAL_Y=6465
# The Warthog USD base-link forward axis has a -90 degree offset from the
# root prim's +X heading.  The container bearing is 119.2 deg in map space,
# therefore the root heading must be 209.2 deg for the *RGB optical axis* to
# face it (rather than placing it at the right image edge).
export TILE_STREAM_SPAWN_YAW_DEGREES=209.2
export ORIGIN_SHIFT_AUDIT_DISABLE_CONTAINER_COLLISION=1

# Schedule a single normal paused transaction at 30 s of simulation time.
# This makes the visual test independent of the Warthog drive axis while the
# scene still uses the identical native PhysX + static-tile transaction as a
# production distance-triggered rebase.  Production remains 2 km.
export ORIGIN_SHIFT_AUDIT_REBASE_TRIGGER_M=473
export ORIGIN_SHIFT_AUDIT_REBASE_GRID_M=470
export ORIGIN_SHIFT_AUDIT_FORCE_AFTER_S=30
export ORIGIN_SHIFT_AUDIT_FORCE_DELTA_Y_M=470

exec "${script_dir}/run_origin_shift_rosbag_audit.sh" "$@"
