#!/usr/bin/env python3
"""Isolated Warthog drivetrain experiment on a flat collision plane.

This deliberately does not import the tile streamer, ROS bridge, sensors,
route/FSM code, or any terrain USD.  It references the exact packaged Warthog
USD and applies the same four wheel velocity targets used by the runtime.

Run one variant per process.  The baseline is intentionally unmodified; the
other variants are candidate *live-stage* fixes only.  Nothing here changes
the packaged Warthog USD or the main simulator.
"""

from __future__ import annotations

import csv
from dataclasses import asdict, dataclass, replace
from datetime import datetime
import json
import math
import os
from pathlib import Path

import warthog_rgb_depth_ros2 as runtime

import numpy as np
import omni.usd
from isaacsim.core.api import SimulationContext
from isaacsim.core.prims import SingleArticulation
from pxr import Gf, Usd, UsdGeom, UsdPhysics


MODE = os.environ.get("WARTHOG_DIFF_EXPERIMENT_MODE", "baseline")
DRIVE_SECONDS = float(os.environ.get("WARTHOG_DIFF_EXPERIMENT_DRIVE_SECONDS", "12.0"))
WHEEL_TARGET_RAD_S = float(os.environ.get("WARTHOG_DIFF_EXPERIMENT_WHEEL_TARGET", "1.667"))
SAMPLE_PERIOD_S = 0.10
DIFF_JOINTS = ("left_diff_unit_joint", "right_diff_unit_joint")


@dataclass(frozen=True)
class Variant:
    finite_wheel_motor: bool
    diff_stiffness: float | None = None
    diff_damping: float | None = None
    diff_max_force: float | None = None
    chassis_stability: bool = False
    fixed_diff_units: bool = False


# Stiffness is in the USD angular-drive unit (torque per degree).  These are
# deliberately a small sweep, not a claim that one value is correct before the
# measured flat-ground evidence is available.
VARIANTS = {
    "baseline": Variant(False),
    "finite_motor": Variant(True),
    "diff_hold_20": Variant(True, 20.0, 100.0, 800.0),
    "diff_hold_50": Variant(True, 50.0, 150.0, 1200.0),
    "diff_hold_100": Variant(True, 100.0, 200.0, 1600.0),
    "diff_hold_50_stable": Variant(True, 50.0, 150.0, 1200.0, True),
    "diff_hold_100_stable": Variant(True, 100.0, 200.0, 1600.0, True),
    # Near-rigid alternative that preserves the source articulation topology.
    # This is a physical joint constraint, not a drive-controller correction.
    "diff_hold_1000_stable": Variant(True, 1000.0, 400.0, 5000.0, True),
}


def _yaw_pitch_roll_wxyz(q) -> tuple[float, float, float]:
    w, x, y, z = (float(value) for value in q)
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return yaw, pitch, roll


def _create_scene() -> Usd.Stage:
    # A unique prim path avoids any inherited scene robot, terrain, camera,
    # ROS graph, tile, or controller state from the main application.
    runtime.DEFAULT_CONFIG = replace(
        runtime.DEFAULT_CONFIG,
        robot_prim_path="/World/Experiment/Warthog",
        robots_prim_path="/World/Experiment",
        spawn_x=0.0,
        spawn_y=0.0,
        spawn_z=0.75,
        spawn_yaw_degrees=0.0,
    )
    omni.usd.get_context().new_stage()
    runtime.simulation_app.update()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    stage.DefinePrim("/World/Experiment", "Scope")
    stage.DefinePrim("/World/materials", "Scope")
    runtime._normalize_physics_scene(stage)

    # Top surface is exactly z=0.  The cube is used only as a static collider;
    # no visual terrain or mesh boundary participates in this experiment.
    ground = UsdGeom.Cube.Define(stage, "/World/flat_collision_plane")
    ground.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.10))
    ground.AddScaleOp().Set(Gf.Vec3f(100.0, 100.0, 0.10))
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
    runtime._bind_terrain_traction_material(stage, ground.GetPrim())

    runtime._add_warthog_reference(stage, runtime._resolve_warthog_path())
    runtime._restore_warthog_wheel_colliders(stage)
    runtime._apply_warthog_traction(stage)
    runtime._verify_warthog_tire_contacts(stage)
    return stage


def _configure_variant(stage: Usd.Stage, variant: Variant) -> dict[str, object]:
    if variant.finite_wheel_motor:
        runtime._configure_warthog_wheel_drives(stage)
    if variant.diff_stiffness is None:
        return {"diff_drive": "asset_default", "wheel_drive": "asset_default" if not variant.finite_wheel_motor else "finite_300Nm"}

    values: dict[str, object] = {"wheel_drive": "finite_300Nm", "diff_drive": {}}
    for joint_name in DIFF_JOINTS:
        path = f"{runtime.DEFAULT_CONFIG.robot_prim_path}/joints/{joint_name}"
        joint = stage.GetPrimAtPath(path)
        if not joint.IsValid():
            raise RuntimeError(f"Missing composed differential joint: {path}")
        drive = UsdPhysics.DriveAPI.Get(joint, "angular")
        if not drive.GetPrim().IsValid():
            raise RuntimeError(f"Missing angular drive on differential joint: {path}")
        drive.CreateTargetPositionAttr().Set(0.0)
        drive.CreateTargetVelocityAttr().Set(0.0)
        drive.CreateStiffnessAttr().Set(float(variant.diff_stiffness))
        drive.CreateDampingAttr().Set(float(variant.diff_damping))
        drive.CreateMaxForceAttr().Set(float(variant.diff_max_force))
        values["diff_drive"][joint_name] = {
            "stiffness": variant.diff_stiffness,
            "damping": variant.diff_damping,
            "max_force": variant.diff_max_force,
        }
    if variant.chassis_stability:
        runtime._apply_warthog_stability(stage)
        values["chassis_stability"] = "main_runtime_values"
    return values


def _write_result(output_dir: Path, rows: list[dict[str, object]], summary: dict[str, object]) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = output_dir / "telemetry.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (output_dir / "summary.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    print(f"WARTHOG_DIFF_EXPERIMENT_RESULT summary={output_dir / 'summary.json'} csv={csv_path}", flush=True)


def main() -> int:
    if MODE not in VARIANTS:
        raise ValueError(f"Unknown experiment mode {MODE!r}; choose one of {sorted(VARIANTS)}")
    if DRIVE_SECONDS <= 0.0 or WHEEL_TARGET_RAD_S <= 0.0:
        raise ValueError("drive duration and wheel target must be positive")

    context = None
    warthog = None
    wheel_indices = None
    try:
        stage = _create_scene()
        variant = VARIANTS[MODE]
        applied = _configure_variant(stage, variant)
        context = SimulationContext(
            stage_units_in_meters=1.0,
            physics_dt=1.0 / runtime.SIMULATION_HZ,
            rendering_dt=1.0 / runtime.SIMULATION_HZ,
            physics_prim_path=runtime.DEFAULT_CONFIG.physics_scene_prim_path,
        )
        context.initialize_physics()
        context.play()
        context.step(render=False)
        warthog = SingleArticulation(
            prim_path=runtime.DEFAULT_CONFIG.articulation_prim_path,
            name="warthog_diff_stability_experiment",
        )
        warthog.initialize()
        runtime._place_warthog(warthog)
        wheel_indices = runtime._resolve_wheel_dof_indices(warthog)
        diff_indices = tuple(warthog.get_dof_index(name) for name in DIFF_JOINTS)
        if any(index < 0 for index in diff_indices):
            raise RuntimeError(f"Missing differential DOFs: {diff_indices}")
        runtime._stop_warthog(warthog, wheel_indices)
        # Let contact settle before the command begins.  The actual runtime
        # ramps linear velocity at 1.8 m/s²; it does not instantaneously jump
        # from zero to the 0.5 m/s autonomous target.
        for _ in range(4 * runtime.SIMULATION_HZ):
            context.step(render=False)

        start_position, _ = warthog.get_world_pose()
        rows: list[dict[str, object]] = []
        next_sample_s = 0.0
        elapsed_s = 0.0
        while elapsed_s < DRIVE_SECONDS and runtime.simulation_app.is_running():
            target_scale = min(
                1.0,
                elapsed_s * runtime.DEFAULT_CONFIG.drive_acceleration_mps2
                / (WHEEL_TARGET_RAD_S * runtime.DEFAULT_CONFIG.wheel_radius),
            )
            warthog._articulation_view.set_joint_velocity_targets(
                velocities=np.full(4, WHEEL_TARGET_RAD_S * target_scale), joint_indices=list(wheel_indices)
            )
            context.step(render=False)
            elapsed_s += 1.0 / runtime.SIMULATION_HZ
            if elapsed_s + 1e-9 < next_sample_s:
                continue
            position, orientation = warthog.get_world_pose()
            linear = warthog.get_linear_velocity()
            yaw, pitch, roll = _yaw_pitch_roll_wxyz(orientation)
            joints = warthog.get_joint_positions()
            wheel_velocity = warthog.get_joint_velocities()[list(wheel_indices)]
            wheel_effort = warthog.get_measured_joint_efforts(joint_indices=list(wheel_indices))
            rows.append({
                "time_s": round(elapsed_s, 6),
                "x_m": float(position[0]), "y_m": float(position[1]), "z_m": float(position[2]),
                "yaw_deg": math.degrees(yaw), "pitch_deg": math.degrees(pitch), "roll_deg": math.degrees(roll),
                "vx_mps": float(linear[0]), "vy_mps": float(linear[1]), "vz_mps": float(linear[2]),
                "left_diff_deg": math.degrees(float(joints[diff_indices[0]])),
                "right_diff_deg": math.degrees(float(joints[diff_indices[1]])),
                "fl_rad_s": float(wheel_velocity[0]), "fr_rad_s": float(wheel_velocity[1]),
                "rl_rad_s": float(wheel_velocity[2]), "rr_rad_s": float(wheel_velocity[3]),
                "fl_effort_nm": float(wheel_effort[0]), "fr_effort_nm": float(wheel_effort[1]),
                "rl_effort_nm": float(wheel_effort[2]), "rr_effort_nm": float(wheel_effort[3]),
            })
            next_sample_s += SAMPLE_PERIOD_S

        if not rows:
            raise RuntimeError("No telemetry was captured")
        end = rows[-1]
        displacement = math.hypot(float(end["x_m"]) - float(start_position[0]), float(end["y_m"]) - float(start_position[1]))
        max_abs_pitch = max(abs(float(row["pitch_deg"])) for row in rows)
        max_abs_diff = max(abs(float(row[key])) for row in rows for key in ("left_diff_deg", "right_diff_deg"))
        # The source USD mechanical limit is +/-22.918 degrees.  Passing
        # means it stays comfortably away from that stop while making useful
        # forward progress on an exactly flat plane.
        passed = displacement >= 0.5 * DRIVE_SECONDS * 0.60 and max_abs_pitch < 5.0 and max_abs_diff < 8.0
        output_dir = (
            Path(__file__).resolve().parents[1] / "outputs" / "warthog_diff_stability_experiment"
            / f"{datetime.now().strftime('%Y%m%d_%H%M%S')}_{MODE}"
        )
        summary = {
            "mode": MODE,
            "variant": asdict(variant),
            "applied_live_settings": applied,
            "drive_seconds": DRIVE_SECONDS,
            "wheel_target_rad_s": WHEEL_TARGET_RAD_S,
            "displacement_m": displacement,
            "mean_speed_mps": displacement / DRIVE_SECONDS,
            "max_abs_pitch_deg": max_abs_pitch,
            "max_abs_diff_joint_deg": max_abs_diff,
            "asset_diff_limit_deg": 22.918310,
            "pass": passed,
            "pass_criteria": {
                "mean_speed_mps_min": 0.30,
                "max_abs_pitch_deg_lt": 5.0,
                "max_abs_diff_joint_deg_lt": 8.0,
            },
        }
        _write_result(output_dir, rows, summary)
        print(
            "WARTHOG_DIFF_EXPERIMENT "
            f"mode={MODE} pass={passed} distance={displacement:.3f}m "
            f"mean_speed={displacement / DRIVE_SECONDS:.3f}m/s "
            f"max_pitch={max_abs_pitch:.3f}deg max_diff={max_abs_diff:.3f}deg",
            flush=True,
        )
        return 0 if passed else 2
    finally:
        if warthog is not None and wheel_indices is not None:
            runtime._stop_warthog(warthog, wheel_indices)
        if context is not None:
            context.stop()
        runtime.simulation_app.close()


if __name__ == "__main__":
    raise SystemExit(main())
