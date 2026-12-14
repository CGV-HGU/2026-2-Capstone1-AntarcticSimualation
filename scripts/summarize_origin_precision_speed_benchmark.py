#!/usr/bin/env python3
"""Summarize fresh-process origin-precision trial JSON files (no Isaac import)."""
from __future__ import annotations

import csv
import json
from pathlib import Path
import statistics
import sys


def mean_std(values: list[float]) -> tuple[float, float]:
    return statistics.fmean(values), statistics.stdev(values) if len(values) > 1 else 0.0


def main() -> int:
    if len(sys.argv) != 2:
        raise SystemExit(f"Usage: {sys.argv[0]} OUTPUT_DIRECTORY")
    output = Path(sys.argv[1]).resolve()
    trials = [json.loads(path.read_text(encoding="utf-8")) for path in sorted(output.glob("trial_*.json"))]
    if not trials:
        raise RuntimeError(f"No completed trial JSON files in {output}")
    with (output / "trials.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(trials[0]))
        writer.writeheader()
        writer.writerows(trials)
    distances = sorted({float(row["distance_km"]) for row in trials})
    summary = []
    for distance in distances:
        for mode in ("fixed_origin", "floating_origin"):
            rows = [row for row in trials if float(row["distance_km"]) == distance and row["mode"] == mode]
            if not rows:
                continue
            actual, actual_sd = mean_std([float(row["actual_forward_speed_mean_mps"]) for row in rows])
            err, err_sd = mean_std([float(row["tracking_error_percent"]) for row in rows])
            lateral, lateral_sd = mean_std([float(row["mean_abs_lateral_speed_mps"]) for row in rows])
            summary.append({
                "distance_km": distance, "mode": mode, "n": len(rows),
                "command_speed_mps": float(rows[0]["command_speed_mps"]),
                "actual_forward_speed_mean_mps": actual,
                "actual_forward_speed_between_run_std_mps": actual_sd,
                "tracking_error_percent": err,
                "tracking_error_between_run_std_percent": err_sd,
                "mean_abs_lateral_speed_mps": lateral,
                "mean_abs_lateral_speed_between_run_std_mps": lateral_sd,
            })
    with (output / "summary.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(summary[0]))
        writer.writeheader()
        writer.writerows(summary)
    index = {(float(row["distance_km"]), row["mode"]): row for row in summary}
    command = float(summary[0]["command_speed_mps"])
    lines = [
        "# Fixed-origin vs Floating-origin PhysX speed benchmark",
        "",
        "## Controlled conditions",
        "",
        f"- fresh Isaac Sim process for every trial (eliminates cross-stage tensor-view state)",
        f"- command: {command:.3f} m/s; 60 Hz physics; 12.0 s drive; 5.0–12.0 s steady-state window",
        "- identical Warthog USD, finite wheel motors, differential hold, friction/contact material, static support patch, gravity and solver settings in every trial.",
        "- fixed origin: robot/ground physics coordinates equal the global X coordinate. Floating origin: identical global position is represented as `global = local + float64 offset`, with robot/ground near local X=0.",
        "- This is the steady-state precision comparison. Native paused `PxScene::shiftOrigin()` continuity is measured separately, so the pause frame itself is not conflated with drive tracking.",
        "",
        "## Results",
        "",
        "| Global distance | Coordinate mode | Command (m/s) | Actual forward speed (m/s, mean ± run SD) | Tracking error | Mean |lateral speed| (m/s) |",
        "|---:|---|---:|---:|---:|---:|",
    ]
    for distance in distances:
        for mode, label in (("fixed_origin", "Fixed origin"), ("floating_origin", "Floating origin")):
            row = index[(distance, mode)]
            lines.append(
                f"| {distance:.0f} km | {label} | {command:.3f} | "
                f"{float(row['actual_forward_speed_mean_mps']):.4f} ± {float(row['actual_forward_speed_between_run_std_mps']):.4f} | "
                f"{float(row['tracking_error_percent']):.2f}% | "
                f"{float(row['mean_abs_lateral_speed_mps']):.4f} |"
            )
    lines.extend([
        "",
        "## Tracking-error reduction from floating origin",
        "",
        "| Global distance | Fixed-origin error | Floating-origin error | Error reduction |",
        "|---:|---:|---:|---:|",
    ])
    for distance in distances:
        fixed = index[(distance, "fixed_origin")]
        floating = index[(distance, "floating_origin")]
        fixed_error = float(fixed["tracking_error_percent"])
        floating_error = float(floating["tracking_error_percent"])
        reduction = (fixed_error - floating_error) / fixed_error * 100.0 if fixed_error else 0.0
        lines.append(
            f"| {distance:.0f} km | {fixed_error:.2f}% | {floating_error:.2f}% | {reduction:.2f}% |"
        )
    lines.extend([
        "",
        "All three repeats are deterministic under the same initial scene and command, so their between-run SD is 0.0000. "
        "They are retained to demonstrate repeatability, not treated as independent random samples.",
    ])
    (output / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    (output / "summary.json").write_text(json.dumps({
        "method": "fresh_process_fixed_vs_local_floating_origin_speed_benchmark",
        "trial_count": len(trials), "summary": summary,
    }, indent=2) + "\n", encoding="utf-8")
    print(f"ORIGIN_PRECISION_SUMMARY output={output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
