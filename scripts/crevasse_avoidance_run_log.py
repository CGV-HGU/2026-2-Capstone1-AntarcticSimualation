"""Low-overhead run logging for the short crevasse-avoidance demonstration."""

from __future__ import annotations

from dataclasses import asdict
import csv
import json
from pathlib import Path
import time
from typing import Any

try:  # Package import for pytest; script import for Isaac's python.sh entry point.
    from .crevasse_avoidance_test import TestRoute
except ImportError:  # pragma: no cover - exercised by Isaac's script loader.
    from crevasse_avoidance_test import TestRoute


TRAJECTORY_COLUMNS = (
    "time_s", "x_m", "y_m", "z_m", "yaw_rad", "tile_x", "tile_y",
    "phase", "target_x_m", "target_y_m", "probe_detected", "probe_scanning",
    "scan_confirmed", "scan_yaw_degrees", "trial_distance_m", "trial_side",
    "last_redetection_distance_m", "rgbd_obstacle_detected", "rgbd_obstacle_distance_m",
    # Read-only drivetrain telemetry.  These fields are intentionally logged
    # only; they never feed back into the controller or PhysX.
    "body_vx_mps", "body_vy_mps", "body_wz_rps",
    "wheel_target_left_rad_s", "wheel_target_right_rad_s",
    "wheel_front_left_rad_s", "wheel_front_right_rad_s",
    "wheel_rear_left_rad_s", "wheel_rear_right_rad_s",
    "wheel_front_left_effort_nm", "wheel_front_right_effort_nm",
    "wheel_rear_left_effort_nm", "wheel_rear_right_effort_nm",
    "physics_chassis_yaw_rad",
    # Link-level pose telemetry.  The differential-unit links carry each
    # side's wheels but do not spin with them, making their yaw a stable way
    # to distinguish a joint-frame fault from tyre/terrain contact slip.
    "physics_left_diff_yaw_rad", "physics_right_diff_yaw_rad",
)


class CrevasseAvoidanceRunLogger:
    """Write trajectory samples and important state changes to one run folder."""

    def __init__(
        self,
        output_dir: Path,
        route: TestRoute,
        *,
        sample_period_steps: int = 12,
        tile_size_m: float = 1000.0,
        tile_start_x: int = 1,
        tile_start_y: int = 1,
    ) -> None:
        if sample_period_steps <= 0 or tile_size_m <= 0:
            raise ValueError("sample period and tile size must be positive")
        self.output_dir = output_dir
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self._route = route
        self._sample_period_steps = sample_period_steps
        self._tile_size_m = tile_size_m
        self._tile_start_x = tile_start_x
        self._tile_start_y = tile_start_y
        self._steps = 0
        self._time_s = 0.0
        self._events: list[dict[str, Any]] = []
        self._last_tile: tuple[int, int] | None = None
        self._last_phase: str | None = None
        self._last_target: tuple[float, float] | None = None
        self._last_detected: bool | None = None
        self._last_scanning: bool | None = None
        self._closed = False
        self._wall_started_s = time.perf_counter()
        self._trajectory_file = (self.output_dir / "trajectory.csv").open(
            "w", newline="", encoding="utf-8"
        )
        self._writer = csv.DictWriter(self._trajectory_file, fieldnames=TRAJECTORY_COLUMNS)
        self._writer.writeheader()
        (self.output_dir / "route.json").write_text(
            json.dumps(asdict(route), indent=2) + "\n", encoding="utf-8"
        )

    def _event(self, name: str, x: float, y: float, **fields: Any) -> None:
        self._events.append(
            {"time_s": round(self._time_s, 3), "event": name, "x_m": x, "y_m": y, **fields}
        )

    def _tile_for(self, x: float, y: float) -> tuple[int, int]:
        return (
            self._tile_start_x + int(x // self._tile_size_m),
            self._tile_start_y + int(y // self._tile_size_m),
        )

    def record(
        self,
        *,
        dt: float,
        x: float,
        y: float,
        z: float,
        yaw: float,
        phase: str,
        target: tuple[float, float],
        probe_detected: bool,
        probe_scanning: bool,
        probe_scan_confirmed: bool | None,
        scan_yaw_degrees: float,
        trial_distance_m: float | None = None,
        trial_side: str | None = None,
        last_redetection_distance_m: float | None = None,
        rgbd_obstacle_detected: bool = False,
        rgbd_obstacle_distance_m: float | None = None,
        body_vx_mps: float | None = None,
        body_vy_mps: float | None = None,
        body_wz_rps: float | None = None,
        wheel_target_left_rad_s: float | None = None,
        wheel_target_right_rad_s: float | None = None,
        wheel_actual_rad_s: tuple[float, float, float, float] | None = None,
        wheel_measured_effort_nm: tuple[float, float, float, float] | None = None,
        physics_chassis_yaw_rad: float | None = None,
        physics_left_diff_yaw_rad: float | None = None,
        physics_right_diff_yaw_rad: float | None = None,
    ) -> None:
        if self._closed:
            return
        self._steps += 1
        self._time_s += dt
        tile = self._tile_for(x, y)
        if tile != self._last_tile:
            self._event("tile_enter", x, y, tile_x=tile[0], tile_y=tile[1])
            self._last_tile = tile
        if phase != self._last_phase:
            self._event("phase", x, y, phase=phase)
            self._last_phase = phase
        if target != self._last_target:
            self._event("waypoint", x, y, phase=phase, target_x_m=target[0], target_y_m=target[1])
            self._last_target = target
        if probe_detected != self._last_detected:
            self._event("crevasse_detected", x, y, value=probe_detected)
            self._last_detected = probe_detected
        if probe_scanning != self._last_scanning:
            self._event("fan_scan", x, y, value=probe_scanning)
            self._last_scanning = probe_scanning

        if self._steps % self._sample_period_steps:
            return
        self._writer.writerow(
            {
                "time_s": round(self._time_s, 3), "x_m": x, "y_m": y, "z_m": z,
                "yaw_rad": yaw, "tile_x": tile[0], "tile_y": tile[1], "phase": phase,
                "target_x_m": target[0], "target_y_m": target[1],
                "probe_detected": probe_detected, "probe_scanning": probe_scanning,
                "scan_confirmed": probe_scan_confirmed,
                "scan_yaw_degrees": scan_yaw_degrees,
                "trial_distance_m": trial_distance_m,
                "trial_side": trial_side,
                "last_redetection_distance_m": last_redetection_distance_m,
                "rgbd_obstacle_detected": rgbd_obstacle_detected,
                "rgbd_obstacle_distance_m": rgbd_obstacle_distance_m,
                "body_vx_mps": body_vx_mps,
                "body_vy_mps": body_vy_mps,
                "body_wz_rps": body_wz_rps,
                "wheel_target_left_rad_s": wheel_target_left_rad_s,
                "wheel_target_right_rad_s": wheel_target_right_rad_s,
                "wheel_front_left_rad_s": (
                    wheel_actual_rad_s[0] if wheel_actual_rad_s is not None else None
                ),
                "wheel_front_right_rad_s": (
                    wheel_actual_rad_s[1] if wheel_actual_rad_s is not None else None
                ),
                "wheel_rear_left_rad_s": (
                    wheel_actual_rad_s[2] if wheel_actual_rad_s is not None else None
                ),
                "wheel_rear_right_rad_s": (
                    wheel_actual_rad_s[3] if wheel_actual_rad_s is not None else None
                ),
                "wheel_front_left_effort_nm": (
                    wheel_measured_effort_nm[0]
                    if wheel_measured_effort_nm is not None else None
                ),
                "wheel_front_right_effort_nm": (
                    wheel_measured_effort_nm[1]
                    if wheel_measured_effort_nm is not None else None
                ),
                "wheel_rear_left_effort_nm": (
                    wheel_measured_effort_nm[2]
                    if wheel_measured_effort_nm is not None else None
                ),
                "wheel_rear_right_effort_nm": (
                    wheel_measured_effort_nm[3]
                    if wheel_measured_effort_nm is not None else None
                ),
                "physics_chassis_yaw_rad": physics_chassis_yaw_rad,
                "physics_left_diff_yaw_rad": physics_left_diff_yaw_rad,
                "physics_right_diff_yaw_rad": physics_right_diff_yaw_rad,
            }
        )
        self._trajectory_file.flush()

    def finish(self, reason: str, x: float, y: float) -> None:
        if self._closed:
            return
        self._event("run_finished", x, y, reason=reason)
        self._trajectory_file.flush()
        self._trajectory_file.close()
        (self.output_dir / "events.json").write_text(
            json.dumps(self._events, indent=2) + "\n", encoding="utf-8"
        )
        visited_tiles = sorted(
            {
                (event["tile_x"], event["tile_y"])
                for event in self._events
                if event["event"] == "tile_enter"
            }
        )
        wall_duration_s = time.perf_counter() - self._wall_started_s
        (self.output_dir / "summary.json").write_text(
            json.dumps(
                {
                    "reason": reason,
                    "duration_s": round(self._time_s, 3),
                    "wall_duration_s": round(wall_duration_s, 3),
                    "real_time_factor": round(
                        self._time_s / wall_duration_s, 3
                    ) if wall_duration_s > 0 else None,
                    "samples": self._steps // self._sample_period_steps,
                    "tiles_visited": [f"x{x:04d}_y{y:04d}" for x, y in visited_tiles],
                },
                indent=2,
            ) + "\n",
            encoding="utf-8",
        )
        self._closed = True

    def record_fall(self, x: float, y: float, z: float, vertical_speed_mps: float) -> None:
        """Persist the terminal fall event before the simulator is closed."""
        if not self._closed:
            self._event(
                "crevasse_fall", x, y, z_m=z, vertical_speed_mps=vertical_speed_mps
            )
