#!/usr/bin/env python3
"""Export the Crevasse mesh boundary in world coordinates for ROS 2.

Run with Isaac Sim's python.sh.  The resulting JSON is consumed by
``crevasse_detector.py`` and stores the static danger-area coordinates once.
"""

from __future__ import annotations

import json
from pathlib import Path
import sys

from isaacsim import SimulationApp


simulation_app = SimulationApp({"headless": True})

from pxr import Usd, UsdGeom

from crevasse_geometry import (
    convex_hull,
    merge_components_by_xy_gap,
    polygon_area,
    steep_face_components,
)


PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_USD = PROJECT_ROOT / "assets/ROS_terrain/testing_warthog.usd"
DEFAULT_OUTPUT = PROJECT_ROOT / "assets/ROS_terrain/crevasse_danger_zone.json"
COLLISION_PRIM = "/World/environment/terrain/Collision"
MAX_ABS_NORMAL_Z = 0.20
MIN_STEEP_FACE_COUNT = 8
MIN_FOOTPRINT_AREA_M2 = 4.0
OUTER_EDGE_EXCLUSION_M = 1.0
WALL_COMPONENT_MERGE_GAP_M = 5.0
BUFFER_RADIUS_M = 5.0


def export_zone(usd_path: Path, output_path: Path) -> int:
    stage = Usd.Stage.Open(str(usd_path), load=Usd.Stage.LoadAll)
    if stage is None:
        raise RuntimeError(f"Unable to open USD: {usd_path}")
    collision = stage.GetPrimAtPath(COLLISION_PRIM)
    if not collision.IsValid():
        raise RuntimeError(f"Collision prim not found: {COLLISION_PRIM}")
    terrain_meshes = [
        prim for prim in Usd.PrimRange(collision) if prim.IsA(UsdGeom.Mesh)
    ]
    if not terrain_meshes:
        raise RuntimeError("Collision prim contains no mesh")
    terrain_mesh = max(
        terrain_meshes,
        key=lambda prim: len(UsdGeom.Mesh(prim).GetFaceVertexCountsAttr().Get() or []),
    )
    mesh = UsdGeom.Mesh(terrain_mesh)
    points = mesh.GetPointsAttr().Get() or []
    counts = mesh.GetFaceVertexCountsAttr().Get() or []
    indices = mesh.GetFaceVertexIndicesAttr().Get() or []
    if not points or not counts or not indices:
        raise RuntimeError("Collision terrain mesh has no topology")
    matrix = UsdGeom.XformCache().GetLocalToWorldTransform(terrain_mesh)
    world_points = [matrix.Transform(point) for point in points]

    min_x = min(float(point[0]) for point in world_points)
    max_x = max(float(point[0]) for point in world_points)
    min_y = min(float(point[1]) for point in world_points)
    max_y = max(float(point[1]) for point in world_points)
    wall_components: list[tuple[set[int], int]] = []
    for component, face_count in steep_face_components(
        world_points, counts, indices, MAX_ABS_NORMAL_Z
    ):
        if face_count < MIN_STEEP_FACE_COUNT:
            continue
        xs = [float(world_points[index][0]) for index in component]
        ys = [float(world_points[index][1]) for index in component]
        # The terrain tile's vertical outer skirt is not a crevasse.
        if (
            min(xs) <= min_x + OUTER_EDGE_EXCLUSION_M
            or max(xs) >= max_x - OUTER_EDGE_EXCLUSION_M
            or min(ys) <= min_y + OUTER_EDGE_EXCLUSION_M
            or max(ys) >= max_y - OUTER_EDGE_EXCLUSION_M
        ):
            continue
        wall_components.append((component, face_count))

    merged_components = merge_components_by_xy_gap(
        [component for component, _face_count in wall_components],
        world_points,
        WALL_COMPONENT_MERGE_GAP_M,
    )
    loops: list[list[list[float]]] = []
    loop_heights: list[float] = []
    component_face_counts: list[int] = []
    for component in merged_components:
        footprint = convex_hull(
            [
                (float(world_points[index][0]), float(world_points[index][1]))
                for index in component
            ]
        )
        if len(footprint) < 3 or polygon_area(footprint) < MIN_FOOTPRINT_AREA_M2:
            continue
        loops.append([[x, y] for x, y in footprint])
        loop_heights.append(
            max(float(world_points[index][2]) for index in component) + 0.25
        )
        component_face_counts.append(
            sum(
                face_count
                for wall_component, face_count in wall_components
                if wall_component.issubset(component)
            )
        )

    if not loops:
        raise RuntimeError("No closed Crevasse boundary loops were found")
    payload = {
        "frame_id": "World",
        "buffer_radius_m": BUFFER_RADIUS_M,
        "source_mesh": str(terrain_mesh.GetPath()),
        "footprint_method": "collision-steep-wall-merged-hull",
        "max_abs_normal_z": MAX_ABS_NORMAL_Z,
        "outer_edge_exclusion_m": OUTER_EDGE_EXCLUSION_M,
        "wall_component_merge_gap_m": WALL_COMPONENT_MERGE_GAP_M,
        "terrain_bounds_xy": [[min_x, min_y], [max_x, max_y]],
        "component_face_counts": component_face_counts,
        "boundary_loops_xy": loops,
        "boundary_heights_z": loop_heights,
    }
    output_path.write_text(json.dumps(payload, indent=2) + "\n")
    print(f"Exported {len(loops)} boundary loops to {output_path}")
    return len(loops)


def main() -> int:
    try:
        usd_path = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_USD
        output_path = Path(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_OUTPUT
        export_zone(usd_path, output_path)
        return 0
    except Exception as error:
        print(f"Crevasse-zone export failed: {error}", file=sys.stderr)
        return 1
    finally:
        simulation_app.close()


if __name__ == "__main__":
    raise SystemExit(main())
