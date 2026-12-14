#!/usr/bin/env python3
"""Create a map PNG from one recorded crevasse-avoidance test run."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path


def _read_rows(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def _load_crevasse_loops(path: Path, bounds: tuple[float, float, float, float]):
    if not path.is_file():
        return []
    min_x, max_x, min_y, max_y = bounds
    loops = json.loads(path.read_text(encoding="utf-8")).get("boundary_loops_xy", [])
    selected = []
    for loop in loops:
        xs = [point[0] for point in loop]
        ys = [point[1] for point in loop]
        if max(xs) < min_x or min(xs) > max_x or max(ys) < min_y or min(ys) > max_y:
            continue
        selected.append(loop)
    return selected


def plot_run(
    run_dir: Path, zones_path: Path | None = None, *, show_crevasses: bool = False
) -> Path:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = _read_rows(run_dir / "trajectory.csv")
    if not rows:
        raise RuntimeError("trajectory.csv contains no samples")
    events = json.loads((run_dir / "events.json").read_text(encoding="utf-8"))
    route = json.loads((run_dir / "route.json").read_text(encoding="utf-8"))
    xs = [float(row["x_m"]) for row in rows]
    ys = [float(row["y_m"]) for row in rows]
    pad = 35.0
    bounds = (min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad)

    fig, axis = plt.subplots(figsize=(10, 8))
    axis.set_title("Crevasse avoidance test: trajectory and streamed tiles")
    # The terrain-wide polygons are offline collision-mesh annotations, not
    # knowledge available to the live raycast controller.  Keep them optional
    # so a long-run map foregrounds measured events and trajectory.
    if show_crevasses and zones_path:
        for loop in _load_crevasse_loops(zones_path, bounds):
            px = [point[0] for point in loop] + [loop[0][0]]
            py = [point[1] for point in loop] + [loop[0][1]]
            axis.fill(px, py, color="#e56b2f", alpha=0.24, label="crevasse boundary")
            axis.plot(px, py, color="#c94c13", linewidth=1.3)

    tile_min_x = math.floor(bounds[0] / 1000.0) * 1000.0
    tile_max_x = math.ceil(bounds[1] / 1000.0) * 1000.0
    tile_min_y = math.floor(bounds[2] / 1000.0) * 1000.0
    tile_max_y = math.ceil(bounds[3] / 1000.0) * 1000.0
    for value in range(int(tile_min_x), int(tile_max_x) + 1, 1000):
        axis.axvline(value, color="#65737e", linewidth=0.7, linestyle="--", alpha=0.7)
    for value in range(int(tile_min_y), int(tile_max_y) + 1, 1000):
        axis.axhline(value, color="#65737e", linewidth=0.7, linestyle="--", alpha=0.7)
    axis.plot(xs, ys, color="#102a43", linewidth=1.2, alpha=0.85, label="trajectory")
    axis.scatter(route["start_x"], route["start_y"], marker="o", s=75, color="#00acc1", label="start", zorder=5)
    axis.scatter(route["goal_x"], route["goal_y"], marker="*", s=160, color="#d81b60", label="goal", zorder=5)

    for event in events:
        if event["event"] == "crevasse_detected" and event.get("value"):
            axis.scatter(event["x_m"], event["y_m"], marker="X", s=95, color="#d32f2f", label="ray candidate", zorder=6)
        if event["event"] == "waypoint" and event.get("phase", "").startswith("BYPASS"):
            axis.scatter(event["target_x_m"], event["target_y_m"], marker="D", s=60, color="#6a1b9a", label="bypass waypoint", zorder=6)
        if event["event"] == "crevasse_fall":
            axis.scatter(event["x_m"], event["y_m"], marker="v", s=105, color="#111111", label="crevasse fall", zorder=7)

    handles, labels = axis.get_legend_handles_labels()
    unique = dict(zip(labels, handles))
    axis.legend(unique.values(), unique.keys(), loc="best", fontsize=8)
    axis.set_xlabel("World X [m]")
    axis.set_ylabel("World Y [m]")
    axis.set_aspect("equal", adjustable="box")
    axis.grid(False)
    axis.set_xlim(bounds[0], bounds[1])
    axis.set_ylim(bounds[2], bounds[3])
    output = run_dir / "run_map.png"
    fig.savefig(output, dpi=180)
    plt.close(fig)
    return output


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--zones", type=Path)
    parser.add_argument("--show-crevasses", action="store_true")
    args = parser.parse_args()
    output = plot_run(args.run_dir, args.zones, show_crevasses=args.show_crevasses)
    print(f"Saved run map: {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
