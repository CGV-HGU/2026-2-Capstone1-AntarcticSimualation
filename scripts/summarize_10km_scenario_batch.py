#!/usr/bin/env python3
"""Create per-batch outcome tables and a combined trajectory figure."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path


def _rows(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def _path_length(rows: list[dict[str, str]]) -> float:
    return sum(
        math.dist((float(first["x_m"]), float(first["y_m"])), (float(second["x_m"]), float(second["y_m"])))
        for first, second in zip(rows, rows[1:])
    )


def _classification(reason: str) -> str:
    if reason == "goal_reached":
        return "success"
    if reason == "crevasse_fall":
        return "crevasse_fall"
    if reason == "scenario_progress_stalled":
        return "non_crevasse_progress_stall"
    if reason == "scenario_timeout":
        return "non_crevasse_timeout"
    if reason == "avoidance_exhausted":
        return "crevasse_or_obstacle_avoidance_failure"
    return "runtime_or_unclassified_failure"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch_dir", type=Path)
    args = parser.parse_args()
    batch = args.batch_dir.resolve()
    route = json.loads((batch / "scenario_route.json").read_text(encoding="utf-8"))
    records: list[dict[str, object]] = []
    for run_dir in sorted(path for path in batch.glob("run_*") if path.is_dir()):
        trajectory = run_dir / "trajectory.csv"
        summary = run_dir / "summary.json"
        if not trajectory.is_file() or not summary.is_file():
            records.append({"run": run_dir.name, "status": "failure", "classification": "runtime_or_unclassified_failure", "reason": "no_terminal_artifacts"})
            continue
        rows = _rows(trajectory)
        data = json.loads(summary.read_text(encoding="utf-8"))
        if not rows:
            records.append({"run": run_dir.name, "status": "failure", "classification": "runtime_or_unclassified_failure", "reason": data.get("reason", "empty_trajectory")})
            continue
        final = rows[-1]
        reason = str(data.get("reason", "unknown"))
        classification = _classification(reason)
        records.append(
            {
                "run": run_dir.name,
                "status": "success" if reason == "goal_reached" else "failure",
                "classification": classification,
                "reason": reason,
                "duration_s": data.get("duration_s"),
                "path_length_m": round(_path_length(rows), 2),
                "final_x_m": round(float(final["x_m"]), 3),
                "final_y_m": round(float(final["y_m"]), 3),
            }
        )

    (batch / "batch_summary.json").write_text(json.dumps({"route": route, "runs": records}, indent=2) + "\n", encoding="utf-8")
    lines = ["# 10 km flat/no-crevasse scenario batch", "", "| Run | Result | Cause | Sim time [s] | Path [m] | Final XY [m] |", "|---|---|---|---:|---:|---|"]
    for item in records:
        xy = "-" if "final_x_m" not in item else f"({item['final_x_m']:.1f}, {item['final_y_m']:.1f})"
        lines.append(f"| {item['run']} | {item['status']} | {item['classification']} ({item['reason']}) | {item.get('duration_s', '-')} | {item.get('path_length_m', '-')} | {xy} |")
    success_count = sum(item["status"] == "success" for item in records)
    lines += ["", f"Success rate: **{success_count}/{len(records)}**", "", "A `crevasse_fall` is distinguished from a non-crevasse timeout/stall in the Cause column."]
    (batch / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    figure, axis = plt.subplots(figsize=(14, 7))
    for item in records:
        run_dir = batch / str(item["run"])
        trajectory = run_dir / "trajectory.csv"
        if not trajectory.is_file():
            continue
        rows = _rows(trajectory)
        if not rows:
            continue
        xs, ys = [float(row["x_m"]) for row in rows], [float(row["y_m"]) for row in rows]
        colour = "#1677ff" if item["status"] == "success" else "#d4380d"
        axis.plot(xs, ys, color=colour, alpha=0.62, linewidth=1.2)
        if item["status"] != "success":
            axis.scatter(xs[-1], ys[-1], color=colour, marker="X", s=52, zorder=4)
    axis.scatter(route["start_x"], route["start_y"], color="#00a6a6", s=70, label="start", zorder=5)
    axis.scatter(route["goal_x"], route["goal_y"], color="#7b2cbf", marker="*", s=180, label="goal", zorder=5)
    axis.plot([], [], color="#1677ff", label="successful trajectory")
    axis.plot([], [], color="#d4380d", label="failed trajectory")
    axis.set_title(f"10 km scenario: {success_count}/{len(records)} successful")
    axis.set_xlabel("Global X [m]")
    axis.set_ylabel("Global Y [m]")
    axis.set_aspect("equal", adjustable="box")
    axis.legend(loc="best")
    figure.tight_layout()
    figure.savefig(batch / "batch_trajectories.png", dpi=180)
    plt.close(figure)
    print(f"Batch summary: {batch / 'REPORT.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
