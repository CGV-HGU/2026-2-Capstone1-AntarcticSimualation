#!/usr/bin/env python3
"""Minimal Warthog-only pivot test: no tiles, ROS, sensors, or autonomy."""

from __future__ import annotations

import csv
from dataclasses import replace
from datetime import datetime
import math
from pathlib import Path

import warthog_rgb_depth_ros2 as runtime

import numpy as np
import omni.timeline
import omni.usd
from isaacsim.core.api import SimulationContext
from isaacsim.core.prims import SingleArticulation
from pxr import Gf, UsdGeom, UsdPhysics


def _yaw_from_wxyz(q) -> float:
    w, x, y, z = (float(value) for value in q)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _angle_delta(a: float, b: float) -> float:
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def _make_flat_scene():
    runtime.DEFAULT_CONFIG = replace(
        runtime.DEFAULT_CONFIG,
        spawn_x=0.0,
        spawn_y=0.0,
        spawn_z=0.55,
    )
    omni.usd.get_context().new_stage()
    runtime.simulation_app.update()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    stage.DefinePrim("/World/Robots", "Scope")
    stage.DefinePrim("/World/materials", "Scope")
    physics = UsdPhysics.Scene.Define(stage, runtime.DEFAULT_CONFIG.physics_scene_prim_path)
    physics.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    physics.CreateGravityMagnitudeAttr().Set(9.81)
    ground = UsdGeom.Cube.Define(stage, "/World/flat_ground")
    ground.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.10))
    ground.AddScaleOp().Set(Gf.Vec3f(100.0, 100.0, 0.10))
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
    runtime._bind_terrain_traction_material(stage, ground.GetPrim())
    runtime._add_warthog_reference(stage, runtime._resolve_warthog_path())
    runtime._restore_warthog_wheel_colliders(stage)
    runtime._apply_warthog_traction(stage)
    runtime._configure_warthog_wheel_drives(stage)
    runtime._verify_warthog_tire_contacts(stage)
    return stage


def main() -> int:
    context = None
    warthog = None
    wheel_indices = None
    try:
        _make_flat_scene()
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
            name="warthog_flat_diagnostic",
        )
        warthog.initialize()
        runtime._place_warthog(warthog)
        wheel_indices = runtime._resolve_wheel_dof_indices(warthog)
        runtime._stop_warthog(warthog, wheel_indices)
        for _ in range(runtime.SIMULATION_HZ):
            context.step(render=False)

        phase = "HOLD_0"
        phase_elapsed = 0.0
        phase_yaw = None
        forward_start = None
        rows = []
        while runtime.simulation_app.is_running() and phase != "DONE":
            position, orientation = warthog.get_world_pose()
            velocity = warthog.get_linear_velocity()
            yaw = _yaw_from_wxyz(orientation)
            phase_elapsed += 1.0 / runtime.SIMULATION_HZ
            if phase == "HOLD_0" and phase_elapsed >= 1.0:
                phase, phase_elapsed, phase_yaw = "PIVOT_30", 0.0, yaw
            elif phase == "PIVOT_30" and abs(_angle_delta(yaw, phase_yaw)) >= math.radians(30.0):
                phase, phase_elapsed = "HOLD_30", 0.0
            elif phase == "HOLD_30" and phase_elapsed >= 2.0:
                phase, phase_elapsed, forward_start = "FORWARD_30", 0.0, np.asarray(position[:2])
            elif phase == "FORWARD_30" and np.linalg.norm(np.asarray(position[:2]) - forward_start) >= 8.0:
                phase, phase_elapsed = "HOLD_MID", 0.0
            elif phase == "HOLD_MID" and phase_elapsed >= 2.0:
                phase, phase_elapsed, phase_yaw = "PIVOT_60", 0.0, yaw
            elif phase == "PIVOT_60" and abs(_angle_delta(yaw, phase_yaw)) >= math.radians(30.0):
                phase, phase_elapsed = "HOLD_60", 0.0
            elif phase == "HOLD_60" and phase_elapsed >= 2.0:
                phase, phase_elapsed, forward_start = "FORWARD_60", 0.0, np.asarray(position[:2])
            elif phase == "FORWARD_60" and np.linalg.norm(np.asarray(position[:2]) - forward_start) >= 8.0:
                phase = "DONE"
            targets = (-0.85, 0.85) if phase.startswith("PIVOT") else ((1.40, 1.40) if phase.startswith("FORWARD") else (0.0, 0.0))
            warthog._articulation_view.set_joint_velocity_targets(
                velocities=np.array([targets[0], targets[1], targets[0], targets[1]]),
                joint_indices=list(wheel_indices),
            )
            joint_velocity = warthog.get_joint_velocities()[list(wheel_indices)]
            joint_effort = warthog.get_measured_joint_efforts(joint_indices=list(wheel_indices))
            rows.append((phase, *position, yaw, *velocity, *joint_velocity, *joint_effort))
            context.step(render=False)
        output_dir = Path(__file__).resolve().parents[1] / "outputs" / "warthog_flat_pivot_diagnostic" / datetime.now().strftime("%Y%m%d_%H%M%S")
        output_dir.mkdir(parents=True, exist_ok=True)
        output = output_dir / "flat_pivot.csv"
        with output.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(("phase", "x_m", "y_m", "z_m", "yaw_rad", "vx_mps", "vy_mps", "vz_mps", "fl_rad_s", "fr_rad_s", "rl_rad_s", "rr_rad_s", "fl_effort_nm", "fr_effort_nm", "rl_effort_nm", "rr_effort_nm"))
            writer.writerows(rows)
        print(f"Warthog flat pivot diagnostic complete: {output}", flush=True)
        return 0
    except Exception as error:
        print(f"Warthog flat pivot diagnostic failed: {error}", flush=True)
        return 1
    finally:
        if warthog is not None and wheel_indices is not None:
            runtime._stop_warthog(warthog, wheel_indices)
        if context is not None:
            context.stop()
        runtime.simulation_app.close()


if __name__ == "__main__":
    raise SystemExit(main())
