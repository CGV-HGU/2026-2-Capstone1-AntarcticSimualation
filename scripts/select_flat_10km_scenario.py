#!/usr/bin/env python3
"""Select a conservative straight 10 km corridor from collision meshes.

This is an offline scenario-authoring tool.  Terrain data is used only to
choose a flat, crevasse-clear test corridor; the live rover still receives
only its destination and mounted sensor data.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np


def _arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tile-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--start-tile-x", type=int, default=15)
    parser.add_argument("--start-tile-y", type=int, default=5)
    parser.add_argument(
        "--auto-start-tile-y",
        action="store_true",
        help=(
            "Evaluate every complete horizontal 10 km tile row and select the "
            "safest eligible row.  The default evaluates only --start-tile-y."
        ),
    )
    parser.add_argument("--clearance-m", type=float, default=100.0)
    parser.add_argument("--corridor-half-width-m", type=float, default=75.0)
    parser.add_argument("--max-p95-slope-degrees", type=float, default=8.0)
    parser.add_argument("--max-slope-degrees", type=float, default=15.0)
    parser.add_argument(
        "--allow-hazardous-fallback",
        action="store_true",
        help=(
            "Write the least-hazardous straight corridor when no route satisfies "
            "the safety limits.  This is for failure-characterisation runs only."
        ),
    )
    return parser.parse_args()


def _tile_name(x: int, y: int) -> str:
    return f"x{x:04d}_y{y:04d}"


def _tile_metrics(collision_path: Path):
    """Read reusable surface-grade samples and interior crevasse Y spans."""
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.Open(str(collision_path), load=Usd.Stage.LoadAll)
    meshes = [prim for prim in stage.Traverse() if prim.IsA(UsdGeom.Mesh)]
    if not meshes:
        raise RuntimeError(f"No collision mesh: {collision_path}")
    mesh = UsdGeom.Mesh(max(meshes, key=lambda prim: len(UsdGeom.Mesh(prim).GetFaceVertexCountsAttr().Get() or [])))
    points = np.asarray(mesh.GetPointsAttr().Get() or [], dtype=np.float64)
    counts = list(mesh.GetFaceVertexCountsAttr().Get() or [])
    indices = list(mesh.GetFaceVertexIndicesAttr().Get() or [])
    if len(points) == 0 or not counts or not indices:
        raise RuntimeError(f"Collision mesh has no topology: {collision_path}")

    # Fan-triangulate each polygon type in vectorized batches, then process
    # all resulting triangles at once.  The source collision assets contain
    # both triangles and quads; the former per-face Python loop took minutes
    # per tile row on the 50 km data set.
    polygon_sizes = np.asarray(counts, dtype=np.int64)
    index_array = np.asarray(indices, dtype=np.int64)
    starts = np.concatenate(([0], np.cumsum(polygon_sizes[:-1])))
    triangle_batches: list[np.ndarray] = []
    for polygon_size in np.unique(polygon_sizes):
        if polygon_size < 3:
            continue
        polygon_starts = starts[polygon_sizes == polygon_size]
        first = index_array[polygon_starts]
        for vertex_offset in range(1, int(polygon_size) - 1):
            triangle_batches.append(
                np.column_stack(
                    (
                        first,
                        index_array[polygon_starts + vertex_offset],
                        index_array[polygon_starts + vertex_offset + 1],
                    )
                )
            )
    if not triangle_batches:
        raise RuntimeError(f"Collision mesh has no triangular faces: {collision_path}")
    triangles = np.concatenate(triangle_batches, axis=0)
    vertices = points[triangles]
    normals = np.cross(vertices[:, 1] - vertices[:, 0], vertices[:, 2] - vertices[:, 0])
    magnitudes = np.linalg.norm(normals, axis=1)
    valid = magnitudes > 1e-9
    normal_z = np.zeros_like(magnitudes)
    normal_z[valid] = np.abs(normals[valid, 2] / magnitudes[valid])
    # Faces steeper than 30 degrees are crevasse/hill walls, not drive-surface
    # grade samples.  Including them made an otherwise flat strip appear to
    # have a 40--80 degree P95 grade simply because a nearby crevasse wall
    # crossed the sampling band.
    surface = valid & (normal_z >= math.cos(math.radians(30.0)))
    sample_y = vertices[surface, :, 1].mean(axis=1)
    slopes = np.degrees(np.arccos(np.clip(normal_z[surface], 0.0, 1.0)))

    # A straight east-west route must reject the local Y range of every
    # interior, near-vertical wall.  Merge the wall triangles' Y intervals
    # directly instead of running a Python graph traversal over all mesh
    # faces.  This is deliberately conservative: walls at separate X values
    # but the same Y range remain one blocked interval, which is appropriate
    # for a no-map straight-corridor test.
    min_xy = vertices[:, :, :2].min(axis=1)
    max_xy = vertices[:, :, :2].max(axis=1)
    wall = (
        valid
        & (normal_z <= 0.2)
        & (min_xy[:, 0] > 1.0)
        & (max_xy[:, 0] < 999.0)
        & (min_xy[:, 1] > 1.0)
        & (max_xy[:, 1] < 999.0)
    )
    wall_intervals = (
        np.column_stack((min_xy[wall, 1], max_xy[wall, 1]))
        if np.any(wall)
        else np.empty((0, 2), dtype=np.float64)
    )
    if len(wall_intervals):
        wall_intervals = wall_intervals[np.argsort(wall_intervals[:, 0])]
    spans: list[tuple[float, float]] = []
    if len(wall_intervals):
        # ``wall_intervals`` is sorted by lower endpoint.  Assign an interval
        # to a new component when it no longer overlaps the running upper
        # envelope of the preceding component.
        upper_envelope = np.maximum.accumulate(wall_intervals[:, 1])
        starts = np.r_[True, wall_intervals[1:, 0] > upper_envelope[:-1]]
        group_starts = np.flatnonzero(starts)
        group_ends = np.r_[group_starts[1:], len(wall_intervals)]
        for begin, end in zip(group_starts, group_ends):
            # Tiny isolated triangles are normal mesh noise, not a crevasse.
            if end - begin >= 8:
                spans.append(
                    (
                        float(wall_intervals[begin:end, 0].min()),
                        float(wall_intervals[begin:end, 1].max()),
                    )
                )
    return sample_y, slopes, spans


def main() -> int:
    args = _arguments()
    if args.clearance_m <= 0.0 or args.corridor_half_width_m <= 0.0:
        raise ValueError("clearance and corridor half-width must be positive")
    from tile_manifest import scan_tiles

    tiles = scan_tiles(args.tile_root.resolve())
    min_tile_x = min(x for x, _ in tiles)
    min_tile_y = min(y for _, y in tiles)
    required_x = tuple(range(args.start_tile_x, args.start_tile_x + 11))
    candidate_rows = (
        sorted({tile_y for _, tile_y in tiles})
        if args.auto_start_tile_y
        else [args.start_tile_y]
    )
    complete_rows = [
        tile_y
        for tile_y in candidate_rows
        if all((tile_x, tile_y) in tiles for tile_x in required_x)
    ]
    if not complete_rows:
        raise RuntimeError(
            "10 km corridor is incomplete for every requested row: "
            + ", ".join(_tile_name(tile_x, args.start_tile_y) for tile_x in required_x)
        )

    candidates: list[dict[str, object]] = []
    for tile_y in complete_rows:
        # Cache one 11-tile row at a time.  Keeping all 550 collision meshes'
        # face samples resident would consume gigabytes for no benefit.
        metrics = {
            tile_x: _tile_metrics(tiles[(tile_x, tile_y)].collision_path)
            for tile_x in required_x
        }
        for local_y in range(125, 900, 75):
            grades: list[float] = []
            blocked: list[str] = []
            for tile_x in required_x:
                tile = tiles[(tile_x, tile_y)]
                sample_y, slopes, spans = metrics[tile_x]
                local_slopes = slopes[np.abs(sample_y - float(local_y)) <= args.corridor_half_width_m]
                if len(local_slopes) == 0:
                    blocked.append(f"{tile.name}:no_surface_samples")
                    continue
                grades.extend(float(value) for value in local_slopes)
                if any(lower - args.clearance_m <= local_y <= upper + args.clearance_m for lower, upper in spans):
                    blocked.append(f"{tile.name}:crevasse_clearance")
            if not grades:
                continue
            p95, maximum = float(np.percentile(grades, 95.0)), float(np.max(grades))
            candidates.append(
                {
                    "local_y_m": float(local_y),
                    "tile_y": tile_y,
                    "p95_slope_degrees": round(p95, 3),
                    "max_slope_degrees": round(maximum, 3),
                    "blocked": blocked,
                    "eligible": not blocked and p95 <= args.max_p95_slope_degrees and maximum <= args.max_slope_degrees,
                }
            )

    viable = [candidate for candidate in candidates if candidate["eligible"]]
    diagnostics_path = args.output.with_suffix(".selection_diagnostics.json")
    diagnostics_path.parent.mkdir(parents=True, exist_ok=True)
    diagnostics_path.write_text(
            json.dumps(
                {
                    "required_tile_x": [_tile_name(tile_x, complete_rows[0]) for tile_x in required_x],
                    "evaluated_tile_rows": complete_rows,
                    "limits": {
                        "crevasse_clearance_m": args.clearance_m,
                        "corridor_half_width_m": args.corridor_half_width_m,
                        "max_p95_slope_degrees": args.max_p95_slope_degrees,
                        "max_slope_degrees": args.max_slope_degrees,
                    },
                    "candidates": candidates,
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
    )
    print(f"10 km selection diagnostics: {diagnostics_path}", flush=True)
    if not viable and not args.allow_hazardous_fallback:
        raise RuntimeError(f"No flat, crevasse-clear 10 km candidate:\n{json.dumps(candidates, indent=2)}")
    fallback_used = not viable
    selected = min(
        viable if viable else candidates,
        key=lambda item: (len(item["blocked"]), item["p95_slope_degrees"], item["max_slope_degrees"]),
    )
    selected_tile_y = int(selected["tile_y"])
    start_x = (args.start_tile_x - min_tile_x) * 1000.0 + 500.0
    start_y = (selected_tile_y - min_tile_y) * 1000.0 + float(selected["local_y_m"])
    route = {
            "scenario": (
                "flat_no_crevasse_10km_repeatability_v1"
                if not fallback_used
                else "10km_failure_characterisation_hazard_tolerant_v1"
            ),
            "selection_method": "collision_mesh_surface_grade_and_interior_steep_wall_clearance",
            "runtime_map_usage": "none; runtime receives only goal direction and live sensors",
            "start_x": start_x,
            "start_y": start_y,
            "goal_x": start_x + 10_000.0,
            "goal_y": start_y,
            "waypoints": [[start_x + 10_000.0, start_y]],
            "selection": {
                "start_tile": _tile_name(args.start_tile_x, selected_tile_y),
                "distance_m": 10_000.0,
                "crevasse_clearance_m": args.clearance_m,
                "corridor_half_width_m": args.corridor_half_width_m,
                "selected": selected,
                "safety_limits_satisfied": not fallback_used,
                "fallback_reason": (
                    None
                    if not fallback_used
                    else "No straight 10 km candidate passed the configured slope/crevasse limits"
                ),
                "candidates": candidates,
            },
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(route, indent=2) + "\n", encoding="utf-8")
    print(
            f"{'FALLBACK ' if fallback_used else ''}Selected 10 km corridor: start=({start_x:.1f}, {start_y:.1f}) "
            f"goal=({start_x + 10_000.0:.1f}, {start_y:.1f}); "
            f"p95={selected['p95_slope_degrees']:.2f} deg, max={selected['max_slope_degrees']:.2f} deg",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
