#!/usr/bin/env python3
"""Static Unitree AS2 preview on one production Antarctic terrain tile.

This scene is deliberately visual-only: it references the exact production
``visual_mesh.usdc`` terrain asset but never starts a locomotion controller or
physics timeline.  It is safe to use for screenshots while the AS2 policy
integration remains separate.
"""

from __future__ import annotations

from pathlib import Path

from isaacsim import SimulationApp


PROJECT_ROOT = Path(__file__).resolve().parents[1]
AS2_USD = PROJECT_ROOT / "assets/unitree_as2/generated/as2.usd"
TILE_DIRECTORY = PROJECT_ROOT / "tile_stream_50km/x0011_y0001"
TILE_VISUAL_USD = TILE_DIRECTORY / "visual_mesh.usdc"
HDRI = PROJECT_ROOT / "assets/hdri/snowscape-with-clouds-skydome_2K_1fe0b7fa-a3ab-4ad5-a141-2210689aee08.exr"
SCENE_USD = PROJECT_ROOT / "experiments/as2/as2_antarctic_static_preview.usda"
SNOW_TEXTURE_ROOT = PROJECT_ROOT / "assets/textures"
SNOW_BASE_COLOR = SNOW_TEXTURE_ROOT / "displacment snow_BaseColor.jpg"
SNOW_NORMAL = SNOW_TEXTURE_ROOT / "displacment snow_Normal.jpg"

# x0011_y0001 local coordinates.  This is a flat approach area, away from the
# nearby crevasse wall; the robot is not part of the crevasse test here.
ROBOT_X_M = 500.0
ROBOT_Y_M = 500.0


def _surface_height(mesh_path: Path, x: float, y: float) -> float:
    """Return the highest rendered terrain triangle under a local XY point."""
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
        if not points or not counts or not indices:
            continue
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
                first = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / denominator
                second = ((c[1] - a[1]) * (x - c[0]) + (a[0] - b[0]) * (y - c[1])) / denominator
                third = 1.0 - first - second
                if min(first, second, third) < -1e-6:
                    continue
                height = first * a[2] + second * b[2] + third * c[2]
                highest = height if highest is None else max(highest, height)
    if highest is None:
        raise RuntimeError(f"No terrain surface found below local XY=({x}, {y})")
    return float(highest)


def _create_production_snow_pbr(stage):
    """Mirror the production tile-stream world-projected OmniPBR binding."""
    from pxr import Gf, Sdf, UsdShade

    material_path = "/World/materials/TileSnowPBR"
    material = UsdShade.Material.Define(stage, material_path)
    shader = UsdShade.Shader.Define(stage, f"{material_path}/Shader")
    shader.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
    shader.SetSourceAsset(Sdf.AssetPath("OmniPBR.mdl"), "mdl")
    shader.SetSourceAssetSubIdentifier("OmniPBR", "mdl")
    shader.CreateOutput("out", Sdf.ValueTypeNames.Token)
    material.CreateSurfaceOutput("mdl").ConnectToSource(shader.ConnectableAPI(), "out")

    shader.CreateInput("diffuse_texture", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(SNOW_BASE_COLOR)))
    shader.CreateInput("normalmap_texture", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(SNOW_NORMAL)))
    shader.CreateInput("reflection_roughness_texture_influence", Sdf.ValueTypeNames.Float).Set(0.0)
    shader.CreateInput("reflection_roughness_constant", Sdf.ValueTypeNames.Float).Set(0.82)
    shader.CreateInput("specular_level", Sdf.ValueTypeNames.Float).Set(0.28)
    shader.CreateInput("bump_factor", Sdf.ValueTypeNames.Float).Set(0.22)
    shader.CreateInput("geometry_normal_roughness_strength", Sdf.ValueTypeNames.Float).Set(0.0)
    shader.CreateInput("detail_normalmap_texture", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(SNOW_NORMAL)))
    shader.CreateInput("detail_bump_factor", Sdf.ValueTypeNames.Float).Set(0.10)
    shader.CreateInput("project_uvw", Sdf.ValueTypeNames.Bool).Set(True)
    shader.CreateInput("world_or_object", Sdf.ValueTypeNames.Bool).Set(True)
    shader.CreateInput("texture_scale", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(1.0 / 48.0, 1.0 / 48.0))
    shader.CreateInput("detail_texture_scale", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(1.0 / 7.0, 1.0 / 7.0))
    shader.CreateInput("detail_texture_rotate", Sdf.ValueTypeNames.Float).Set(29.0)
    shader.CreateInput("detail_texture_translate", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(0.317, 0.719))
    return material


def _disable_embedded_env_lights(root) -> None:
    from pxr import Usd

    for prim in Usd.PrimRange(root):
        if prim.GetName().lower() == "env_light":
            prim.SetActive(False)


def main() -> None:
    for asset in (AS2_USD, TILE_VISUAL_USD, HDRI, SNOW_BASE_COLOR, SNOW_NORMAL):
        if not asset.is_file():
            raise FileNotFoundError(f"Required preview asset is missing: {asset}")

    app = SimulationApp({"headless": False, "renderer": "RayTracedLighting"})
    try:
        import carb.settings
        import omni.usd
        from isaacsim.core.utils.viewports import set_camera_view
        from lighting import sun_ray_direction
        from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade

        # Align to the visual mesh rather than the collision mesh: this is a
        # screenshot scene, so visible foot contact is the authoritative cue.
        terrain_z = _surface_height(TILE_VISUAL_USD, ROBOT_X_M, ROBOT_Y_M)
        context = omni.usd.get_context()
        context.new_stage()
        stage = context.get_stage()
        UsdGeom.Xform.Define(stage, Sdf.Path("/World"))
        UsdGeom.Xform.Define(stage, Sdf.Path("/World/environment"))
        UsdGeom.Xform.Define(stage, Sdf.Path("/World/Robots"))

        terrain = UsdGeom.Xform.Define(stage, Sdf.Path("/World/environment/x0011_y0001_Visual"))
        terrain.GetPrim().GetReferences().AddReference(str(TILE_VISUAL_USD))

        settings = carb.settings.get_settings()
        settings.set_bool("/rtx/post/backgroundZeroAlpha/enabled", False)
        settings.set_int("/rtx/background/source/type", 0)
        settings.set_bool("/rtx/materialDb/syncLoads", True)
        settings.set_bool("/rtx/hydra/materialSyncLoads", True)
        snow_material = _create_production_snow_pbr(stage)

        dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/DomeLight"))
        dome.CreateIntensityAttr().Set(500.0)
        dome.CreateColorAttr().Set(Gf.Vec3f(1.0, 1.0, 1.0))
        dome.CreateSpecularAttr().Set(1.0)
        dome.CreateExposureAttr().Set(1.0)
        dome.CreateTextureFileAttr().Set(Sdf.AssetPath(str(HDRI)))
        dome.CreateTextureFormatAttr().Set(UsdLux.Tokens.latlong)
        dome.GetPrim().CreateAttribute("visibleInPrimaryRay", Sdf.ValueTypeNames.Bool).Set(True)
        sun = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/SunLight"))
        sun.CreateIntensityAttr().Set(500.0)
        sun.CreateColorAttr().Set(Gf.Vec3f(1.0, 1.0, 1.0))
        sun.CreateDiffuseAttr().Set(1.0)
        sun.CreateSpecularAttr().Set(1.0)
        sun.CreateAngleAttr().Set(0.5)
        sun_direction = sun_ray_direction(35.0, 30.0)
        UsdGeom.Xformable(sun.GetPrim()).AddOrientOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(
            Gf.Rotation(Gf.Vec3d(0.0, 0.0, -1.0), Gf.Vec3d(*sun_direction)).GetQuat()
        )

        robot = UsdGeom.Xform.Define(stage, Sdf.Path("/World/Robots/AS2"))
        robot.GetPrim().GetReferences().AddReference(str(AS2_USD))
        robot_translate = robot.AddTranslateOp()
        robot_translate.Set(Gf.Vec3d(ROBOT_X_M, ROBOT_Y_M, 0.0))

        for _ in range(18):
            app.update()
        _disable_embedded_env_lights(terrain.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(terrain.GetPrim()).Bind(
            snow_material, bindingStrength=UsdShade.Tokens.strongerThanDescendants
        )
        # Do not assume an arbitrary base clearance.  Compute AS2's composed
        # visual lowest point, then translate it exactly onto the visible snow.
        bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_], useExtentsHint=True)
        as2_lowest_z = bbox_cache.ComputeWorldBound(robot.GetPrim()).ComputeAlignedRange().GetMin()[2]
        robot_translate.Set(Gf.Vec3d(ROBOT_X_M, ROBOT_Y_M, terrain_z - float(as2_lowest_z)))
        for _ in range(4):
            app.update()
        SCENE_USD.parent.mkdir(parents=True, exist_ok=True)
        stage.GetRootLayer().Export(str(SCENE_USD))

        set_camera_view(
            eye=[ROBOT_X_M - 4.5, ROBOT_Y_M - 5.5, terrain_z + 2.3],
            target=[ROBOT_X_M, ROBOT_Y_M, terrain_z + 0.35],
            camera_prim_path="/OmniverseKit_Persp",
        )
        print(f"AS2 Antarctic static preview ready: {SCENE_USD}", flush=True)
        print(
            f"Terrain tile=x0011_y0001; robot local=({ROBOT_X_M:.1f}, {ROBOT_Y_M:.1f}, visual-ground z={terrain_z:.2f}) m; "
            "fixed-base visual pose only; no physics or locomotion controller.",
            flush=True,
        )
        while app.is_running():
            app.update()
    finally:
        app.close()


if __name__ == "__main__":
    main()
