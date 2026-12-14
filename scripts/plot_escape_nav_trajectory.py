#!/usr/bin/env python3
"""Render one recorded ESCAPE-Nav start-relative trajectory as a PNG."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory", type=Path, help="trajectory_raw.csv")
    parser.add_argument("output", type=Path, help="PNG output path")
    parser.add_argument("--goal-x", type=float, default=2000.0)
    parser.add_argument("--goal-y", type=float, default=0.0)
    args = parser.parse_args()

    rows: list[dict[str, float]] = []
    with args.trajectory.open(newline="", encoding="utf-8") as source:
        for row in csv.DictReader(source):
            rows.append({key: float(row[key]) for key in ("x_m", "y_m", "elapsed_s", "dist_to_goal_m")})
    if not rows:
        raise RuntimeError(f"No trajectory samples: {args.trajectory}")

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    xs = [row["x_m"] for row in rows]
    ys = [row["y_m"] for row in rows]
    start, end = rows[0], rows[-1]
    displacement = ((end["x_m"] - start["x_m"]) ** 2 + (end["y_m"] - start["y_m"]) ** 2) ** 0.5

    figure, axis = plt.subplots(figsize=(13, 5.5))
    axis.plot([start["x_m"], args.goal_x], [start["y_m"], args.goal_y], "--", color="#aeb7c2", linewidth=1.5, label="Goal direction")
    axis.plot(xs, ys, color="#1677ff", linewidth=2.5, label="Recorded trajectory")
    axis.scatter(start["x_m"], start["y_m"], s=110, color="#22a06b", edgecolors="white", linewidths=1.3, zorder=3, label="Start")
    axis.scatter(end["x_m"], end["y_m"], s=115, color="#f08c00", edgecolors="white", linewidths=1.3, zorder=3, label="Last recorded pose")
    axis.scatter(args.goal_x, args.goal_y, s=220, marker="*", color="#dc3545", edgecolors="white", linewidths=0.8, zorder=3, label="2 km goal")
    axis.annotate(
        f"Last pose\n({end['x_m']:.1f}, {end['y_m']:.1f}) m",
        xy=(end["x_m"], end["y_m"]), xytext=(16, -32), textcoords="offset points",
        fontsize=10, color="#4a3a00", arrowprops={"arrowstyle": "->", "color": "#a66d00"},
    )
    figure.suptitle("ESCAPE-Nav trajectory — 2026-11-18 2 km eastbound run", y=0.97, fontsize=14, weight="bold")
    figure.text(
        0.5, 0.91,
        f"Last recorded progress: {displacement:.1f} m | Remaining goal distance: {end['dist_to_goal_m']:.1f} m | Elapsed: {end['elapsed_s']:.0f} s",
        ha="center", va="center", fontsize=10, color="#495057",
    )
    axis.set_xlabel("Start-relative X [m]")
    axis.set_ylabel("Start-relative Y [m]")
    axis.grid(True, linestyle=":", linewidth=0.8, color="#c9d1d9")
    axis.set_aspect("equal", adjustable="box")
    axis.legend(loc="upper right", frameon=True)
    axis.set_xlim(min(-50.0, min(xs) - 50.0), args.goal_x + 90.0)
    y_extent = max(100.0, abs(min(ys)), abs(max(ys)))
    axis.set_ylim(-y_extent, y_extent)
    figure.subplots_adjust(top=0.80, bottom=0.18, left=0.08, right=0.99)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(args.output, dpi=180, facecolor="white")
    print(f"Saved ESCAPE-Nav trajectory map: {args.output}")


if __name__ == "__main__":
    main()
