#!/usr/bin/env python3
"""Build the final terrain from separate visual, collision, and container USDs.

Run with Isaac Sim's python.sh.  The script preserves a one-time backup beside
the final USD and is safe to run again after the replacement is complete.
"""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import sys

from isaacsim import SimulationApp


simulation_app = SimulationApp({"headless": True})

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade


PROJECT_ROOT = Path(__file__).resolve().parents[1]
FINAL_USD = PROJECT_ROOT / "assets/ROS_terrain/testing_warthog.usd"
TERRAIN_PATH = "/World/environment/terrain"
# Change only this selection to swap between the covered and original terrain.
VISUAL_ASSET = PROJECT_ROOT / "assets/no_cre_visual_mesh.usdc"
ASSETS = (
    ("Visual", VISUAL_ASSET),
    ("Collision", PROJECT_ROOT / "assets/collision_mesh.usdc"),
    ("Containers", PROJECT_ROOT / "assets/container_mesh.usdc"),
)
VISUAL_MATERIAL_PATH = "/World/materials/TerrainOmniPBR"
COLLISION_TRANSLATION = Gf.Vec3d(0.0, 0.0, 0.0)


def _apply_visual_omnipbr(stage: Usd.Stage) -> UsdShade.Material:
    """Create one reusable OmniPBR material and bind it to the Visual asset."""
    stage.DefinePrim("/World/materials", "Scope")
    material = UsdShade.Material.Define(stage, VISUAL_MATERIAL_PATH)
    shader = UsdShade.Shader.Define(stage, f"{VISUAL_MATERIAL_PATH}/Shader")
    shader.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
    shader.SetSourceAsset(Sdf.AssetPath("OmniPBR.mdl"), "mdl")
    shader.SetSourceAssetSubIdentifier("OmniPBR", "mdl")
    shader.CreateOutput("out", Sdf.ValueTypeNames.Token)
    shader.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(
        Gf.Vec3f(0.82, 0.86, 0.88)
    )
    shader.CreateInput(
        "reflection_roughness_constant", Sdf.ValueTypeNames.Float
    ).Set(0.72)
    shader.CreateInput("metallic_constant", Sdf.ValueTypeNames.Float).Set(0.0)
    material.CreateSurfaceOutput("mdl").ConnectToSource(
        shader.ConnectableAPI(), "out"
    )

    visual = stage.GetPrimAtPath(f"{TERRAIN_PATH}/Visual")
    if not visual.IsValid():
        raise RuntimeError("Visual prim was not created")
    UsdShade.MaterialBindingAPI.Apply(visual).Bind(
        material, UsdShade.Tokens.strongerThanDescendants
    )
    return material


def _apply_container_material_fallback(stage: Usd.Stage) -> int:
    """Use color PBR inputs when the ver4 container image set is unavailable."""
    visual_root = f"{TERRAIN_PATH}/Visual"
    fallbacks = {
        "Container_Mat": Gf.Vec3f(0.62, 0.19, 0.06),  # weathered orange
        "Container": Gf.Vec3f(0.04, 0.20, 0.52),  # shipping blue
    }
    changed = 0
    for material_name, color in fallbacks.items():
        shader_prim = stage.GetPrimAtPath(
            f"{visual_root}/_materials/{material_name}/Principled_BSDF"
        )
        if not shader_prim.IsValid():
            continue
        shader = UsdShade.Shader(shader_prim)
        # The USD references Container_*.jpg files that were not delivered
        # alongside 1km_vis_ver4.usdc.  Disconnect those missing maps so the
        # Preview Surface compiles as a valid, colored PBR material instead.
        for input_name in ("diffuseColor", "metallic", "roughness", "normal"):
            shader_input = shader.GetInput(input_name)
            if shader_input:
                shader_input.DisconnectSource()
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color)
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.55)
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.48)
        changed += 1
    return changed


def _disable_embedded_environment_lights(stage: Usd.Stage) -> int:
    """Disable environment lights authored inside referenced mesh assets.

    A visual asset may carry an ``env_light`` prim.  It overrides the project
    DomeLight/Antarctic sun whenever it is left active.  Lighting belongs
    exclusively under ``/World/light``.
    """
    disabled = 0
    for asset_name in ("Visual", "Collision", "Containers"):
        asset_root = stage.GetPrimAtPath(f"{TERRAIN_PATH}/{asset_name}")
        for prim in Usd.PrimRange(asset_root):
            if prim.GetName().lower() == "env_light":
                prim.SetActive(False)
                disabled += 1
    return disabled


def _apply_triangle_collisions(root_prim: Usd.Prim, label: str) -> list[Usd.Prim]:
    meshes = [prim for prim in Usd.PrimRange(root_prim) if prim.IsA(UsdGeom.Mesh)]
    if not meshes:
        raise RuntimeError(f"{label} asset contains no collision meshes")
    for mesh in meshes:
        UsdPhysics.CollisionAPI.Apply(mesh)
        mesh_collision = UsdPhysics.MeshCollisionAPI.Apply(mesh)
        mesh_collision.CreateApproximationAttr().Set(UsdPhysics.Tokens.none)
    return meshes


def replace(usd_path: Path) -> None:
    if not usd_path.is_file():
        raise FileNotFoundError(f"Final USD not found: {usd_path}")
    for _name, asset_path in ASSETS:
        if not asset_path.is_file():
            raise FileNotFoundError(f"Terrain USD not found: {asset_path}")

    stage = Usd.Stage.Open(str(usd_path), load=Usd.Stage.LoadAll)
    if stage is None:
        raise RuntimeError(f"Unable to open USD: {usd_path}")
    terrain = UsdGeom.Xform.Define(stage, TERRAIN_PATH).GetPrim()
    legacy_names = (
        "Crevasse",
        "Visual",
        "Physics",
        "Collision",
        "Containers",
        "Surface",
        "meshes",
    )
    needs_replacement = any(
        terrain.GetChild(name).IsValid()
        for name in legacy_names
        if name not in ("Visual", "Collision")
    ) or not terrain.GetChild("Collision").IsValid()
    backup_path = usd_path.with_name(f"{usd_path.stem}.pre_ver4_meshes{usd_path.suffix}")
    if needs_replacement and not backup_path.exists():
        shutil.copy2(usd_path, backup_path)
        print(f"Backup: {backup_path}")

    for child_name in legacy_names:
        child_path = f"{TERRAIN_PATH}/{child_name}"
        if stage.GetPrimAtPath(child_path).IsValid():
            stage.RemovePrim(child_path)

    # The legacy scene's RenderSettings prim selects a 1x1 black environment
    # texture.  Render settings remain globally active even after being moved
    # beneath /World/environment, so it overrides the HDR DomeLight.
    legacy_render_path = "/World/environment/render"
    if stage.GetPrimAtPath(legacy_render_path).IsValid():
        stage.RemovePrim(legacy_render_path)

    layer_directory = usd_path.parent
    for child_name, asset_path in ASSETS:
        asset_stage = Usd.Stage.Open(str(asset_path), load=Usd.Stage.LoadNone)
        asset_default_prim = asset_stage.GetDefaultPrim() if asset_stage else None
        if not asset_default_prim:
            raise RuntimeError(f"{asset_path.name} has no default prim")
        prim = UsdGeom.Xform.Define(stage, f"{TERRAIN_PATH}/{child_name}").GetPrim()
        relative_asset = os.path.relpath(asset_path, layer_directory).replace(os.sep, "/")
        prim.GetReferences().ClearReferences()
        prim.GetReferences().AddReference(
            relative_asset, asset_default_prim.GetPath()
        )
        prim.CreateAttribute("terrain:role", Sdf.ValueTypeNames.Token).Set(
            child_name.lower()
        )

    disabled_visual_lights = _disable_embedded_environment_lights(stage)
    visual_material = _apply_visual_omnipbr(stage)
    container_fallbacks = _apply_container_material_fallback(stage)

    collision = stage.GetPrimAtPath(f"{TERRAIN_PATH}/Collision")
    containers = stage.GetPrimAtPath(f"{TERRAIN_PATH}/Containers")
    # Keep physics active while hiding the collision-only render surface.
    collision_xform = UsdGeom.Xformable(collision)
    collision_xform.AddTranslateOp(
        precision=UsdGeom.XformOp.PrecisionDouble
    ).Set(COLLISION_TRANSLATION)
    UsdGeom.Imageable(collision).MakeInvisible()
    UsdGeom.Imageable(containers).MakeVisible()
    collision_meshes = _apply_triangle_collisions(collision, "Collision")
    container_collision_meshes = _apply_triangle_collisions(containers, "Containers")

    # Keep the authored scene readable even when opened directly in Isaac Sim.
    # The runtime sets the same HDR path with an absolute project path.
    light_root = "/World/light"
    dome = UsdLux.DomeLight.Define(stage, f"{light_root}/DomeLight")
    UsdGeom.Imageable(dome.GetPrim()).MakeVisible()
    dome.GetIntensityAttr().Set(500.0)
    dome.GetColorAttr().Set(Gf.Vec3f(1.0, 1.0, 1.0))
    dome.GetSpecularAttr().Set(1.0)
    dome.GetExposureAttr().Set(1.0)
    dome.GetTextureFileAttr().Set(
        Sdf.AssetPath("../hdri/snowscape-with-clouds-skydome_2K_1fe0b7fa-a3ab-4ad5-a141-2210689aee08.exr")
    )
    dome.GetTextureFormatAttr().Set(UsdLux.Tokens.latlong)
    dome.GetPrim().RemoveProperty("inputs:visibleInPrimaryRay")
    dome.GetPrim().CreateAttribute(
        "visibleInPrimaryRay", Sdf.ValueTypeNames.Bool
    ).Set(True)
    sun = UsdLux.DistantLight.Define(stage, f"{light_root}/SunLight")
    UsdGeom.Imageable(sun.GetPrim()).MakeVisible()
    sun.GetIntensityAttr().Set(500.0)
    sun.GetColorAttr().Set(Gf.Vec3f(1.0, 1.0, 1.0))
    sun.GetDiffuseAttr().Set(1.0)
    sun.GetSpecularAttr().Set(1.0)
    sun.GetAngleAttr().Set(0.5)

    terrain.SetChildrenReorder(["Visual", "Collision", "Containers"])
    stage.GetRootLayer().Save()

    children = [child.GetName() for child in terrain.GetChildren()]
    if children != ["Visual", "Collision", "Containers"]:
        raise RuntimeError(f"Unexpected terrain children after replacement: {children}")
    collision_count = sum(
        1
        for prim in Usd.PrimRange(collision)
        if "PhysicsCollisionAPI" in prim.GetAppliedSchemas()
    )
    if collision_count != len(collision_meshes):
        raise RuntimeError(
            f"Collision was applied to {collision_count}/{len(collision_meshes)} meshes"
        )
    container_collision_count = sum(
        1
        for prim in Usd.PrimRange(containers)
        if "PhysicsCollisionAPI" in prim.GetAppliedSchemas()
    )
    if container_collision_count != len(container_collision_meshes):
        raise RuntimeError(
            "Collision was applied to "
            f"{container_collision_count}/{len(container_collision_meshes)} container meshes"
        )
    if not dome.GetPrim().GetAttribute("visibleInPrimaryRay").Get():
        raise RuntimeError("DomeLight is not visible in primary rays")
    visual = stage.GetPrimAtPath(f"{TERRAIN_PATH}/Visual")
    material_targets = (
        visual.GetRelationship("material:binding").GetTargets()
        if visual.HasRelationship("material:binding")
        else []
    )
    if visual_material.GetPath() not in material_targets:
        raise RuntimeError("TerrainOmniPBR is not bound to the Visual prim")
    print(f"Saved: {usd_path}")
    print(f"  {TERRAIN_PATH}/Visual -> assets/{VISUAL_ASSET.name}")
    print(f"  Visual material -> {VISUAL_MATERIAL_PATH} (OmniPBR)")
    print(
        f"  {TERRAIN_PATH}/Collision -> assets/collision_mesh.usdc "
        f"({collision_count} hidden collision meshes, "
        f"translation={tuple(COLLISION_TRANSLATION)})"
    )
    print(
        f"  {TERRAIN_PATH}/Containers -> assets/container_mesh.usdc "
        f"({container_collision_count} visible collision meshes)"
    )
    print(f"  Container PBR fallbacks: {container_fallbacks}")
    print(f"  Disabled visual env_light prims: {disabled_visual_lights}")


def main() -> int:
    try:
        replace(Path(sys.argv[1]) if len(sys.argv) > 1 else FINAL_USD)
        return 0
    except Exception as error:
        print(f"ver4 terrain replacement failed: {error}", file=sys.stderr)
        return 1
    finally:
        simulation_app.close()


if __name__ == "__main__":
    raise SystemExit(main())
