#!/usr/bin/env python3
"""Controlled fixed-origin vs native floating-origin speed benchmark.

This is deliberately a *physics* benchmark, not a terrain/route benchmark.
Every trial uses the same composed Warthog USD, wheel drive profile, tyre and
ground materials, solver time step, flat support geometry and wheel command.
The one experimental variable is the coordinate frame used by PhysX:

* ``fixed_origin``: robot and static support remain at their global X value.
* ``floating_origin``: the identical global location is represented by a
  float64 map-origin offset and robot/ground physics coordinates near zero.

The floating condition is the *steady post-rebase state* used by the
tile-streaming runtime: the global map coordinate is retained as float64, but
the running PhysX scene contains local coordinates.  This intentionally does
not add a pause/shift event to every speed sample; pause-event continuity is a
different metric and was already verified by the native origin-shift audit.
Thus a comparison at 1/2/5/10/20 km isolates coordinate precision rather than
the one-frame pause transaction or the vehicle setup.

Run with Isaac Sim's python.sh, normally through
``scripts/run_origin_precision_speed_benchmark.sh``.  Results are written to
``outputs/origin_precision_speed_benchmark/<timestamp>/``.
"""

from __future__ import annotations

import csv
from dataclasses import dataclass, replace
from datetime import datetime
import json
import math
import os
from pathlib import Path
import statistics
import sys

# This imports SimulationApp and must happen before omni/Isaac imports.  Its
# --headless-check switch makes this benchmark headless without changing the
# normal simulator configuration.
import warthog_rgb_depth_ros2 as runtime

import numpy as np
import omni.usd
from isaacsim.core.api import SimulationContext
from isaacsim.core.prims import SingleArticulation
from pxr import Gf, UsdGeom, UsdPhysics


DISTANCES_KM = tuple(
    float(value)
    for value in os.environ.get("ORIGIN_PRECISION_DISTANCES_KM", "1,2,5,10,20").split(",")
)
REPEATS = int(os.environ.get("ORIGIN_PRECISION_REPEATS", "3"))
COMMAND_SPEED_MPS = float(os.environ.get("ORIGIN_PRECISION_COMMAND_SPEED_MPS", "0.50"))
SETTLE_SECONDS = float(os.environ.get("ORIGIN_PRECISION_SETTLE_SECONDS", "4.0"))
DRIVE_SECONDS = float(os.environ.get("ORIGIN_PRECISION_DRIVE_SECONDS", "12.0"))
STEADY_START_SECONDS = float(os.environ.get("ORIGIN_PRECISION_STEADY_START_SECONDS", "5.0"))
SAMPLE_PERIOD_SECONDS = float(os.environ.get("ORIGIN_PRECISION_SAMPLE_PERIOD_SECONDS", "0.10"))
SINGLE_MODE = os.environ.get("ORIGIN_PRECISION_SINGLE_MODE", "")
SINGLE_DISTANCE_KM = os.environ.get("ORIGIN_PRECISION_SINGLE_DISTANCE_KM", "")
SINGLE_REPETITION = os.environ.get("ORIGIN_PRECISION_SINGLE_REPETITION", "")
SINGLE_OUTPUT_DIR = os.environ.get("ORIGIN_PRECISION_OUTPUT_DIR", "")


@dataclass(frozen=True)
class TrialSpec:
    distance_m: float
    mode: str  # fixed_origin or floating_origin
    repetition: int


def _forward_and_lateral_axes(orientation_wxyz) -> tuple[np.ndarray, np.ndarray]:
    """World directions of the Warthog local +X (drive) and +Y axes."""
    w, x, y, z = (float(value) for value in orientation_wxyz)
    forward = np.array((
        1.0 - 2.0 * (y * y + z * z),
        2.0 * (x * y + w * z),
        2.0 * (x * z - w * y),
    ), dtype=float)
    lateral = np.array((
        2.0 * (x * y - w * z),
        1.0 - 2.0 * (x * x + z * z),
        2.0 * (y * z + w * x),
    ), dtype=float)
    return forward / np.linalg.norm(forward), lateral / np.linalg.norm(lateral)


def _add_or_set_translate(prim, xyz: tuple[float, float, float], suffix: str) -> None:
    xform = UsdGeom.Xformable(prim)
    name = f"xformOp:translate:{suffix}"
    op = next((candidate for candidate in xform.GetOrderedXformOps() if candidate.GetOpName() == name), None)
    if op is None:
        op = xform.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionDouble, opSuffix=suffix)
    op.Set(Gf.Vec3d(*(float(value) for value in xyz)))


def _configure_production_drive(stage) -> None:
    """Use the currently validated, finite Warthog drive/contact profile.

    This profile is applied identically to every mode and distance.  It is
    deliberately defined here rather than relying on authored infinite asset
    motors so that the result is not dominated by a known USD-drive artefact.
    """
    runtime._restore_warthog_wheel_colliders(stage)
    runtime._bind_terrain_traction_material(stage, stage.GetPrimAtPath("/World/flat_collision_plane"))
    runtime._apply_warthog_traction(stage)
    runtime._verify_warthog_tire_contacts(stage)
    runtime._configure_warthog_wheel_drives(stage)
    # Differential-unit hold and bounded chassis dynamics are the validated
    # production stability profile from the isolated Warthog experiment.
    for joint_name in ("left_diff_unit_joint", "right_diff_unit_joint"):
        joint = stage.GetPrimAtPath(f"{runtime.DEFAULT_CONFIG.robot_prim_path}/joints/{joint_name}")
        if not joint.IsValid():
            raise RuntimeError(f"Missing differential joint: {joint.GetPath()}")
        drive = UsdPhysics.DriveAPI.Get(joint, "angular")
        if not drive.GetPrim().IsValid():
            raise RuntimeError(f"Missing angular drive: {joint.GetPath()}")
        drive.CreateTargetPositionAttr().Set(0.0)
        drive.CreateTargetVelocityAttr().Set(0.0)
        drive.CreateStiffnessAttr().Set(100.0)
        drive.CreateDampingAttr().Set(200.0)
        drive.CreateMaxForceAttr().Set(1600.0)
    runtime._apply_warthog_stability(stage)


def _create_scene(physical_x_m: float) -> UsdGeom.Xform:
    """Create the shared test scene at one physical X coordinate."""
    runtime.DEFAULT_CONFIG = replace(
        runtime.DEFAULT_CONFIG,
        robot_prim_path="/World/Benchmark/Warthog",
        robots_prim_path="/World/Benchmark",
        spawn_x=float(physical_x_m),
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
    stage.DefinePrim("/World/Benchmark", "Scope")
    stage.DefinePrim("/World/materials", "Scope")
    runtime._normalize_physics_scene(stage)

    # 100 m x 100 m support patch.  It is translated with the same global
    # position as the robot in both A/B conditions; no huge terrain mesh or
    # rendering asset is involved in this precision measurement.
    ground = UsdGeom.Cube.Define(stage, "/World/flat_collision_plane")
    _add_or_set_translate(ground.GetPrim(), (physical_x_m, 0.0, -0.10), "global")
    ground.AddScaleOp().Set(Gf.Vec3f(50.0, 50.0, 0.10))
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())

    runtime._add_warthog_reference(stage, runtime._resolve_warthog_path())
    _configure_production_drive(stage)
    return ground


def _run_trial(spec: TrialSpec, output_dir: Path) -> dict[str, object]:
    if spec.mode not in {"fixed_origin", "floating_origin"}:
        raise ValueError(f"Invalid mode: {spec.mode}")
    context = None
    warthog = None
    wheel_indices = None
    telemetry: list[dict[str, object]] = []
    try:
        # Both trials refer to exactly the same map location.  Only the
        # physical representation differs: fixed origin uses global X=D;
        # floating origin uses local X=0 plus a float64 global offset D.
        global_origin_offset_m = spec.distance_m if spec.mode == "floating_origin" else 0.0
        physical_start_x_m = spec.distance_m - global_origin_offset_m
        _create_scene(physical_start_x_m)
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
            name="origin_precision_benchmark_warthog",
        )
        warthog.initialize()
        runtime._place_warthog(warthog)
        wheel_indices = runtime._resolve_wheel_dof_indices(warthog)
        runtime._stop_warthog(warthog, wheel_indices)

        for _ in range(round(SETTLE_SECONDS * runtime.SIMULATION_HZ)):
            context.step(render=False)
        pre_pause_pose, pre_pause_orientation = warthog.get_world_pose()
        drive_start_pose, _ = warthog.get_world_pose()
        wheel_target_rad_s = COMMAND_SPEED_MPS / runtime.DEFAULT_CONFIG.wheel_radius
        elapsed = 0.0
        next_sample = 0.0
        while elapsed < DRIVE_SECONDS and runtime.simulation_app.is_running():
            # Match the established Warthog flat-drive experiment: the speed
            # request reaches its plateau through the normal 1.8 m/s² ramp,
            # not a one-frame motor step.
            target_scale = min(
                1.0,
                elapsed * runtime.DEFAULT_CONFIG.drive_acceleration_mps2 / COMMAND_SPEED_MPS,
            )
            warthog._articulation_view.set_joint_velocity_targets(
                velocities=np.full(4, wheel_target_rad_s * target_scale), joint_indices=list(wheel_indices)
            )
            context.step(render=False)
            elapsed += 1.0 / runtime.SIMULATION_HZ
            if elapsed + 1e-9 < next_sample:
                continue
            position, orientation = warthog.get_world_pose()
            velocity = np.asarray(warthog.get_linear_velocity(), dtype=float)
            forward, lateral = _forward_and_lateral_axes(orientation)
            local_x = float(position[0])
            global_x = local_x + global_origin_offset_m
            wheel_speeds = warthog.get_joint_velocities()[list(wheel_indices)]
            telemetry.append({
                "distance_km": spec.distance_m / 1000.0,
                "mode": spec.mode,
                "repetition": spec.repetition,
                "time_s": round(elapsed, 6),
                "local_x_m": local_x,
                "global_x_m": global_x,
                "y_m": float(position[1]),
                "z_m": float(position[2]),
                "forward_speed_mps": float(np.dot(velocity, forward)),
                "lateral_speed_mps": float(np.dot(velocity, lateral)),
                "speed_magnitude_mps": float(np.linalg.norm(velocity)),
                "wheel_mean_rad_s": float(np.mean(wheel_speeds)),
            })
            next_sample += SAMPLE_PERIOD_SECONDS

        if not telemetry:
            raise RuntimeError("No telemetry samples captured")
        steady = [row for row in telemetry if float(row["time_s"]) >= STEADY_START_SECONDS]
        if len(steady) < 5:
            raise RuntimeError("Steady-state sample window is empty")
        forward_speeds = [float(row["forward_speed_mps"]) for row in steady]
        lateral_speeds = [float(row["lateral_speed_mps"]) for row in steady]
        final_pose, _ = warthog.get_world_pose()
        forward_displacement = float(final_pose[0]) - float(drive_start_pose[0])
        # Direction is fixed +X by command; use its signed component so a
        # numerical reversal cannot look successful through a norm.
        actual_speed = statistics.fmean(forward_speeds)
        trial = {
            "distance_km": spec.distance_m / 1000.0,
            "distance_m": spec.distance_m,
            "mode": spec.mode,
            "repetition": spec.repetition,
            "command_speed_mps": COMMAND_SPEED_MPS,
            "wheel_command_rad_s": wheel_target_rad_s,
            "actual_forward_speed_mean_mps": actual_speed,
            "actual_forward_speed_std_mps": statistics.stdev(forward_speeds) if len(forward_speeds) > 1 else 0.0,
            "mean_abs_lateral_speed_mps": statistics.fmean(abs(value) for value in lateral_speeds),
            "tracking_error_abs_mps": abs(COMMAND_SPEED_MPS - actual_speed),
            "tracking_error_percent": abs(COMMAND_SPEED_MPS - actual_speed) / COMMAND_SPEED_MPS * 100.0,
            "forward_displacement_m": forward_displacement,
            "initial_local_x_m": float(pre_pause_pose[0]),
            "global_origin_offset_m": global_origin_offset_m,
            "global_position_reconstruction_error_m": abs(
                (float(pre_pause_pose[0]) + global_origin_offset_m) - spec.distance_m
            ),
        }
        return trial
    finally:
        if telemetry:
            name = f"telemetry_{spec.mode}_{int(spec.distance_m / 1000):02d}km_r{spec.repetition}.csv"
            with (output_dir / name).open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=list(telemetry[0]))
                writer.writeheader()
                writer.writerows(telemetry)
        if warthog is not None and wheel_indices is not None:
            try:
                runtime._stop_warthog(warthog, wheel_indices)
            except Exception:
                pass
        if context is not None:
            try:
                context.stop()
            except Exception:
                pass


def _mean_and_std(values: list[float]) -> tuple[float, float]:
    return statistics.fmean(values), statistics.stdev(values) if len(values) > 1 else 0.0


def main() -> int:
    if not DISTANCES_KM or any(value <= 0.0 for value in DISTANCES_KM):
        raise ValueError("ORIGIN_PRECISION_DISTANCES_KM must contain positive distances")
    if REPEATS < 1 or COMMAND_SPEED_MPS <= 0.0 or DRIVE_SECONDS <= STEADY_START_SECONDS:
        raise ValueError("Invalid benchmark repetition, speed, or time parameters")
    if not (SINGLE_MODE and SINGLE_DISTANCE_KM and SINGLE_REPETITION and SINGLE_OUTPUT_DIR):
        raise RuntimeError(
            "Run this benchmark through run_origin_precision_speed_benchmark.sh; "
            "each trial requires a fresh Isaac Sim process."
        )
    if SINGLE_MODE not in {"fixed_origin", "floating_origin"}:
        raise ValueError(f"Invalid ORIGIN_PRECISION_SINGLE_MODE: {SINGLE_MODE}")
    output_dir = Path(SINGLE_OUTPUT_DIR).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    spec = TrialSpec(
        distance_m=float(SINGLE_DISTANCE_KM) * 1000.0,
        mode=SINGLE_MODE,
        repetition=int(SINGLE_REPETITION),
    )
    try:
        print(
            f"ORIGIN_PRECISION_TRIAL start distance={spec.distance_m / 1000.0:.0f}km "
            f"mode={spec.mode} repeat={spec.repetition}", flush=True,
        )
        result = _run_trial(spec, output_dir)
        trial_path = output_dir / (
            f"trial_{spec.mode}_{int(spec.distance_m / 1000):02d}km_r{spec.repetition}.json"
        )
        trial_path.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        print(
            "ORIGIN_PRECISION_TRIAL done "
            f"distance={spec.distance_m / 1000.0:.0f}km mode={spec.mode} repeat={spec.repetition} "
            f"actual={float(result['actual_forward_speed_mean_mps']):.5f}m/s "
            f"error={float(result['tracking_error_percent']):.3f}% "
            f"global_reconstruction_error="
            f"{float(result['global_position_reconstruction_error_m']):.6f}m",
            flush=True,
        )
        return 0
    except Exception as error:
        # Preserve partial result files for diagnosis; never convert a failed
        # native transaction into a fabricated successful measurement.
        print(f"ORIGIN_PRECISION_BENCHMARK_FAILED error={error}", flush=True)
        return 1
    finally:
        runtime.simulation_app.close()


if __name__ == "__main__":
    raise SystemExit(main())
