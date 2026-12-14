#!/usr/bin/env python3
"""Build a collision-mesh-only, low-slope route through the streamed tiles.

This is an offline pre-planner.  It does not use the crevasse danger-zone
file and it does not affect the runtime raycast safety gate.  Instead it
samples the same collision USD meshes used by PhysX, rejects steep terrain,
and saves a sequence of world-XY waypoints for the autonomous runtime.
"""

from __future__ import annotations

import argparse
import heapq
import json
import math
from pathlib import Path
from typing import Iterable

import numpy as np


def _arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tile-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--start", nargs=2, type=float, default=(500.0, 500.0))
    parser.add_argument("--goal", nargs=2, type=float, default=(9500.0, 4858.898943540674))
    parser.add_argument("--cell-size", type=float, default=50.0)
    parser.add_argument("--max-slope", type=float, default=18.0)
    return parser.parse_args()


def _tile_index(directory: Path) -> tuple[int, int] | None:
    try:
        x_text, y_text = directory.name.split("_")
        return int(x_text[1:]), int(y_text[1:])
    except (ValueError, IndexError):
        return None


def _collision_files(tile_root: Path) -> list[tuple[int, int, Path]]:
    files: list[tuple[int, int, Path]] = []
    for collision in sorted(tile_root.glob("x*_y*/collision_mesh.usdc")):
        index = _tile_index(collision.parent)
        if index is not None:
            files.append((*index, collision))
    if not files:
        raise RuntimeError(f"No x####_y####/collision_mesh.usdc files below {tile_root}")
    return files


def _smooth_height(height: np.ndarray) -> np.ndarray:
    """Fill sparse cells and apply a small 3x3 terrain smoothing kernel."""
    valid = np.isfinite(height)
    values = np.where(valid, height, 0.0)
    weights = valid.astype(float)
    for _ in range(4):
        sum_values = np.zeros_like(values)
        sum_weights = np.zeros_like(weights)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                source_values = np.roll(np.roll(values, dy, axis=0), dx, axis=1)
                source_weights = np.roll(np.roll(weights, dy, axis=0), dx, axis=1)
                sum_values += source_values
                sum_weights += source_weights
        fill = ~valid & (sum_weights > 0.0)
        values[fill] = sum_values[fill] / sum_weights[fill]
        weights[fill] = 1.0
        valid |= fill
    # Do not let rolled edge values fill the opposite map edge.
    values[~valid] = np.nan
    blurred_sum = np.zeros_like(values)
    blurred_weight = np.zeros_like(weights)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            shifted_values = np.roll(np.roll(values, dy, axis=0), dx, axis=1)
            shifted_weights = np.roll(np.roll(valid.astype(float), dy, axis=0), dx, axis=1)
            blurred_sum += np.nan_to_num(shifted_values) * shifted_weights
            blurred_weight += shifted_weights
    smoothed = np.divide(
        blurred_sum, blurred_weight, out=np.full_like(values, np.nan), where=blurred_weight > 0
    )
    smoothed[~valid] = np.nan
    return smoothed


def _build_height_grid(tile_root: Path, cell_size: float):
    from pxr import Usd, UsdGeom

    files = _collision_files(tile_root)
    min_tile_x = min(x for x, _, _ in files)
    min_tile_y = min(y for _, y, _ in files)
    max_tile_x = max(x for x, _, _ in files)
    max_tile_y = max(y for _, y, _ in files)
    tile_size = 1000.0
    width_m = (max_tile_x - min_tile_x + 1) * tile_size
    height_m = (max_tile_y - min_tile_y + 1) * tile_size
    width = math.ceil(width_m / cell_size)
    height = math.ceil(height_m / cell_size)
    grid = np.full((height, width), -np.inf, dtype=np.float64)

    for tile_x, tile_y, path in files:
        stage = Usd.Stage.Open(str(path))
        meshes = [prim for prim in stage.Traverse() if prim.IsA(UsdGeom.Mesh)]
        if not meshes:
            raise RuntimeError(f"No mesh in collision asset: {path}")
        for prim in meshes:
            points = np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get(), dtype=np.float64)
            if points.size == 0:
                continue
            points = points.reshape((-1, 3))
            local_x = points[:, 0]
            local_y = points[:, 1]
            # Tiled assets normally use local 0--1000 m points; accept an
            # already-global asset too so planner input stays format-agnostic.
            x_local = local_x.min() >= -1.0 and local_x.max() <= tile_size + 1.0
            y_local = local_y.min() >= -1.0 and local_y.max() <= tile_size + 1.0
            global_x = local_x + ((tile_x - min_tile_x) * tile_size if x_local else 0.0)
            global_y = local_y + ((tile_y - min_tile_y) * tile_size if y_local else 0.0)
            gx = np.floor(global_x / cell_size).astype(int)
            gy = np.floor(global_y / cell_size).astype(int)
            keep = (gx >= 0) & (gx < width) & (gy >= 0) & (gy < height)
            np.maximum.at(grid, (gy[keep], gx[keep]), points[keep, 2])

    grid[grid == -np.inf] = np.nan
    return grid, (min_tile_x, min_tile_y), (max_tile_x, max_tile_y)


def _nearest_safe(point, safe: np.ndarray, cell_size: float) -> tuple[int, int]:
    x, y = point
    row = int(np.clip(math.floor(y / cell_size), 0, safe.shape[0] - 1))
    col = int(np.clip(math.floor(x / cell_size), 0, safe.shape[1] - 1))
    if safe[row, col]:
        return row, col
    candidates = np.argwhere(safe)
    if len(candidates) == 0:
        raise RuntimeError("Terrain grid contains no drivable cell")
    distances = (candidates[:, 0] - row) ** 2 + (candidates[:, 1] - col) ** 2
    nearest = candidates[int(np.argmin(distances))]
    return int(nearest[0]), int(nearest[1])


def _a_star(slope: np.ndarray, max_slope: float, start, goal, cell_size: float):
    safe = np.isfinite(slope) & (slope <= max_slope)
    start = _nearest_safe(start, safe, cell_size)
    goal = _nearest_safe(goal, safe, cell_size)
    queue = [(0.0, start)]
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    cost = {start: 0.0}
    neighbors = tuple(
        (dy, dx, math.hypot(dy, dx))
        for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dy or dx
    )
    while queue:
        _, current = heapq.heappop(queue)
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            return list(reversed(path)), start, goal, safe
        for dy, dx, diagonal_distance in neighbors:
            nxt = (current[0] + dy, current[1] + dx)
            if not (0 <= nxt[0] < safe.shape[0] and 0 <= nxt[1] < safe.shape[1]) or not safe[nxt]:
                continue
            # Beyond 4°, each extra degree becomes progressively expensive.
            grade_penalty = 1.0 + 0.10 * max(0.0, float(slope[nxt]) - 4.0) ** 2
            trial = cost[current] + cell_size * diagonal_distance * grade_penalty
            if trial >= cost.get(nxt, float("inf")):
                continue
            cost[nxt] = trial
            came_from[nxt] = current
            heuristic = math.hypot(goal[0] - nxt[0], goal[1] - nxt[1]) * cell_size
            heapq.heappush(queue, (trial + heuristic, nxt))
    return None, start, goal, safe


def _line_is_safe(first, last, safe: np.ndarray) -> bool:
    span = max(abs(last[0] - first[0]), abs(last[1] - first[1]))
    for step in range(span + 1):
        ratio = step / max(1, span)
        row = round(first[0] + (last[0] - first[0]) * ratio)
        col = round(first[1] + (last[1] - first[1]) * ratio)
        if not safe[row, col]:
            return False
    return True


def _simplify(path: list[tuple[int, int]], safe: np.ndarray) -> list[tuple[int, int]]:
    simplified = [path[0]]
    index = 0
    while index < len(path) - 1:
        farthest = index + 1
        for candidate in range(index + 2, len(path)):
            if not _line_is_safe(path[index], path[candidate], safe):
                break
            farthest = candidate
        simplified.append(path[farthest])
        index = farthest
    return simplified


def _world_waypoints(path: Iterable[tuple[int, int]], cell_size: float) -> list[list[float]]:
    return [[round((col + 0.5) * cell_size, 3), round((row + 0.5) * cell_size, 3)] for row, col in path]


def main() -> int:
    args = _arguments()
    if args.cell_size <= 0 or args.max_slope <= 0:
        raise ValueError("cell-size and max-slope must be positive")
    height, min_tile, max_tile = _build_height_grid(args.tile_root.resolve(), args.cell_size)
    smoothed = _smooth_height(height)
    dz_dy, dz_dx = np.gradient(smoothed, args.cell_size)
    slope = np.degrees(np.arctan(np.hypot(dz_dx, dz_dy)))
    path, start_cell, goal_cell, safe = _a_star(
        slope, args.max_slope, args.start, args.goal, args.cell_size
    )
    if path is None:
        raise RuntimeError(
            f"No route below {args.max_slope:.1f} degrees; raise --max-slope or choose another destination"
        )
    simplified = _simplify(path, safe)
    waypoints = _world_waypoints(simplified, args.cell_size)
    raw_slopes = [slope[row, col] for row, col in path]
    # Preserve the user-designated start; nodes after it are planned targets,
    # including the nearest safe cell to the requested goal.
    route = {
            "planner": "collision_mesh_low_slope_astar_v1",
            "tile_range": {"minimum": list(min_tile), "maximum": list(max_tile)},
            "cell_size_m": args.cell_size,
            "max_slope_degrees": args.max_slope,
            "start_x": args.start[0], "start_y": args.start[1],
            "goal_x": waypoints[-1][0], "goal_y": waypoints[-1][1],
            "waypoints": waypoints[1:],
            "raw_grid_nodes": len(path),
            "simplified_waypoints": len(waypoints) - 1,
            "route_length_m": round(sum(math.dist(a, b) for a, b in zip(waypoints, waypoints[1:])), 2),
            "slope_degrees": {
                "route_mean": round(float(np.nanmean(raw_slopes)), 3),
                "route_max": round(float(np.nanmax(raw_slopes)), 3),
                "map_mean": round(float(np.nanmean(slope)), 3),
            },
            "start_cell": list(start_cell), "goal_cell": list(goal_cell),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(route, indent=2) + "\n", encoding="utf-8")
    print(
        "Low-slope route written: "
        f"{args.output} | {route['simplified_waypoints']} waypoint(s), "
        f"{route['route_length_m']:.0f} m, max grade={route['slope_degrees']['route_max']:.1f} deg",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
