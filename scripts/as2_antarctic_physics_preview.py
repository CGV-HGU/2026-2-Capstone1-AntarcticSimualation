#!/usr/bin/env python3
"""Show official Unitree AS2 as a free-base PhysX articulation on Antarctic snow.

This is a contact/appearance validation scene, not an AS2 locomotion demo:
the source URDF is imported with ``fix_base=False`` and all feet collide with
the terrain.  A neutral standing joint pose is held by ordinary PhysX joint
drives only so the uncommanded quadruped does not collapse before a screenshot.
No gait, velocity command, ROS graph, Warthog asset, or tile-stream runtime is
loaded here.
"""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np

from isaacsim import SimulationApp


PROJECT_ROOT = Path(__file__).resolve().parents[1]
AS2_USD = PROJECT_ROOT / "assets/unitree_as2/generated/free_base/as2.usd"
TILE_DIRECTORY = PROJECT_ROOT / "tile_stream_50km/x0011_y0001"
TILE_VISUAL_USD = TILE_DIRECTORY / "visual_mesh.usdc"
TILE_COLLISION_USD = TILE_DIRECTORY / "collision_mesh.usdc"
HDRI = PROJECT_ROOT / "assets/hdri/snowscape-with-clouds-skydome_2K_1fe0b7fa-a3ab-4ad5-a141-2210689aee08.exr"
SCENE_USD = PROJECT_ROOT / "experiments/as2/as2_antarctic_physics_preview.usda"

# A flat approach area in x0011_y0001, away from the crevasse wall.
ROBOT_X_M = 500.0
ROBOT_Y_M = 500.0
SIMULATION_HZ = 120
SETTLE_SECONDS = 2.0

# AS2's conventional neutral stand pose (rad).  These are only static joint
# targets for a physically free robot; they are not a walking controller.
STAND_POSE_RAD = {
    "FL_hip_joint": 0.10, "FL_thigh_joint": 0.90, "FL_calf_joint": -1.80,
    "FR_hip_joint": -0.10, "FR_thigh_joint": 0.90, "FR_calf_joint": -1.80,
    "RL_hip_joint": 0.10, "RL_thigh_joint": 0.90, "RL_calf_joint": -1.80,
    "RR_hip_joint": -0.10, "RR_thigh_joint": 0.90, "RR_calf_joint": -1.80,
}


def _surface_height(mesh_path: Path, x: float, y: float) -> float:
    """Return the terrain triangle height at the requested local XY point."""
    from pxr import Gf, Usd, UsdGeom

    source_stage = Usd.Stage.Open(str(mesh_path), load=Usd.Stage.LoadAll)
    transform_cache = UsdGeom.XformCache()
    highest: float | None = None
    for prim in source_stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        mesh = UsdGeom.Mesh(prim)
        points = mesh.GetPointsAttr().Get() or []
        counts = mesh.GetFaceVertexCountsAttr().Get() or []
        indices = mesh.GetFaceVertexIndicesAttr().Get() or []
        matrix = transform_cache.GetLocalToWorldTransform(prim)
        world_points = [matrix.Transform(Gf.Vec3d(point)) for point in points]
        cursor = 0
        for count in counts:
            face = indices[cursor : cursor + count]
            cursor += count
            if count < 3:
                continue
            for index in range(1, count - 1):
                a, b, c = (world_points[face[0]], world_points[face[index]], world_points[face[index + 1]])
                denominator = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
                if abs(denominator) < 1e-9:
                    continue
                u = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / denominator
                v = ((c[1] - a[1]) * (x - c[0]) + (a[0] - b[0]) * (y - c[1])) / denominator
                w = 1.0 - u - v
                if min(u, v, w) >= -1e-6:
                    z = u * a[2] + v * b[2] + w * c[2]
                    highest = z if highest is None else max(highest, z)
    if highest is None:
        raise RuntimeError(f"No terrain triangle at local XY=({x}, {y})")
    return float(highest)


def _disable_embedded_env_lights(root) -> None:
    from pxr import Usd

    for prim in Usd.PrimRange(root):
        if prim.GetName().lower() == "env_light":
            prim.SetActive(False)


def _enable_triangle_collision(root) -> int:
    """Turn the terrain collision reference into a static triangle collider."""
    from pxr import Usd, UsdGeom, UsdPhysics

    meshes = [prim for prim in Usd.PrimRange(root) if prim.IsA(UsdGeom.Mesh)]
    if not meshes:
        raise RuntimeError(f"Collision reference contains no mesh: {root.GetPath()}")
    for mesh in meshes:
        UsdPhysics.CollisionAPI.Apply(mesh).CreateCollisionEnabledAttr().Set(True)
        UsdPhysics.MeshCollisionAPI.Apply(mesh).CreateApproximationAttr().Set(UsdPhysics.Tokens.none)
    return len(meshes)


def _configure_stand_drives(stage, robot_root) -> int:
    """Add finite position drives to the 12 official AS2 revolute joints."""
    from pxr import Usd, UsdPhysics

    configured = 0
    for prim in Usd.PrimRange(robot_root):
        name = prim.GetName()
        if name not in STAND_POSE_RAD or not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
        is_calf = name.endswith("calf_joint")
        # USD angular drives use degrees; gains here are deliberately finite.
        drive.CreateTargetPositionAttr().Set(float(np.degrees(STAND_POSE_RAD[name])))
        drive.CreateTargetVelocityAttr().Set(0.0)
        drive.CreateStiffnessAttr().Set(1.15 if is_calf else 0.80)
        drive.CreateDampingAttr().Set(0.085 if is_calf else 0.065)
        drive.CreateMaxForceAttr().Set(75.0 if is_calf else 50.0)
        configured += 1
    if configured != len(STAND_POSE_RAD):
        raise RuntimeError(f"Expected 12 AS2 revolute joints, configured {configured}")
    return configured


def main() -> None:
    required = (AS2_USD, TILE_VISUAL_USD, TILE_COLLISION_USD, HDRI)
    for asset in required:
        if not asset.is_file():
            raise FileNotFoundError(f"Required physics preview asset is missing: {asset}")

    headless = os.environ.get("AS2_PREVIEW_HEADLESS", "0") == "1"
    app = SimulationApp({"headless": headless, "renderer": "RayTracedLighting"})
    try:
        import carb.settings
        import omni.usd
        from isaacsim.core.api import SimulationContext
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.viewports import set_camera_view
        from lighting import sun_ray_direction
        from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

        terrain_z = _surface_height(TILE_VISUAL_USD, ROBOT_X_M, ROBOT_Y_M)
        context = omni.usd.get_context()
        context.new_stage()
        stage = context.get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        world = UsdGeom.Xform.Define(stage, "/World")
        stage.SetDefaultPrim(world.GetPrim())
        UsdGeom.Xform.Define(stage, "/World/environment")
        UsdGeom.Xform.Define(stage, "/World/Robots")
        physics = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
        physics.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
        physics.CreateGravityMagnitudeAttr().Set(9.81)

        visual = UsdGeom.Xform.Define(stage, "/World/environment/x0011_y0001_Visual")
        visual.GetPrim().GetReferences().AddReference(str(TILE_VISUAL_USD))
        collision = UsdGeom.Xform.Define(stage, "/World/environment/x0011_y0001_Collision")
        collision.GetPrim().GetReferences().AddReference(str(TILE_COLLISION_USD))

        settings = carb.settings.get_settings()
        settings.set_bool("/rtx/post/backgroundZeroAlpha/enabled", False)
        settings.set_int("/rtx/background/source/type", 0)
        settings.set_bool("/rtx/materialDb/syncLoads", True)
        settings.set_bool("/rtx/hydra/materialSyncLoads", True)
        dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
        dome.CreateIntensityAttr().Set(500.0)
        dome.CreateExposureAttr().Set(1.0)
        dome.CreateTextureFileAttr().Set(Sdf.AssetPath(str(HDRI)))
        dome.CreateTextureFormatAttr().Set(UsdLux.Tokens.latlong)
        dome.GetPrim().CreateAttribute("visibleInPrimaryRay", Sdf.ValueTypeNames.Bool).Set(True)
        sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
        sun.CreateIntensityAttr().Set(500.0)
        sun.CreateAngleAttr().Set(0.5)
        direction = sun_ray_direction(35.0, 30.0)
        UsdGeom.Xformable(sun.GetPrim()).AddOrientOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(
            Gf.Rotation(Gf.Vec3d(0.0, 0.0, -1.0), Gf.Vec3d(*direction)).GetQuat()
        )

        robot = UsdGeom.Xform.Define(stage, "/World/Robots/AS2")
        robot.GetPrim().GetReferences().AddReference(str(AS2_USD))
        # Start above the snow; contact settles the free base rather than an
        # arbitrary visual-bounding-box offset pretending it is on the ground.
        robot.AddTranslateOp().Set(Gf.Vec3d(ROBOT_X_M, ROBOT_Y_M, terrain_z + 0.58))

        for _ in range(20):
            app.update()
        _disable_embedded_env_lights(visual.GetPrim())
        collision_mesh_count = _enable_triangle_collision(collision.GetPrim())
        drive_count = _configure_stand_drives(stage, robot.GetPrim())
        SCENE_USD.parent.mkdir(parents=True, exist_ok=True)
        stage.GetRootLayer().Export(str(SCENE_USD))

        simulation = SimulationContext(
            stage_units_in_meters=1.0,
            physics_dt=1.0 / SIMULATION_HZ,
            rendering_dt=1.0 / 60.0,
            physics_prim_path="/World/physicsScene",
        )
        simulation.initialize_physics()
        simulation.play()
        robot_articulation = SingleArticulation("/World/Robots/AS2", name="as2_free_base_contact_preview")
        robot_articulation.initialize()
        dof_names = list(robot_articulation.dof_names)
        missing = sorted(set(STAND_POSE_RAD).difference(dof_names))
        if missing:
            raise RuntimeError(f"Free-base AS2 imported without expected DOFs: {missing}; got {dof_names}")
        targets = robot_articulation.get_joint_positions()
        for name, radians in STAND_POSE_RAD.items():
            targets[robot_articulation.get_dof_index(name)] = radians
        robot_articulation.set_joint_positions(targets)
        for _ in range(int(SETTLE_SECONDS * SIMULATION_HZ)):
            simulation.step(render=True)
        position, orientation = robot_articulation.get_world_pose()
        velocity = robot_articulation.get_linear_velocity()
        simulation.pause()

        if not headless:
            set_camera_view(
                eye=[float(position[0]) - 4.0, float(position[1]) - 4.8, float(position[2]) + 2.0],
                target=[float(position[0]), float(position[1]), float(position[2]) + 0.15],
                camera_prim_path="/OmniverseKit_Persp",
            )
        print(f"AS2 Antarctic physics preview ready: {SCENE_USD}", flush=True)
        print(
            "AS2_MODE=free-base articulation; "
            f"terrain_collision_meshes={collision_mesh_count}; stand_drives={drive_count}; "
            f"terrain_z={terrain_z:.3f}; "
            f"settled_world_xyz=({position[0]:.3f}, {position[1]:.3f}, {position[2]:.3f}); "
            f"linear_speed={float(np.linalg.norm(velocity)):.5f} m/s",
            flush=True,
        )
        print("Simulation is paused after real foot/terrain contact settling; no gait is running.", flush=True)
        if not headless:
            while app.is_running():
                app.update()
    finally:
        app.close()


if __name__ == "__main__":
    main()
