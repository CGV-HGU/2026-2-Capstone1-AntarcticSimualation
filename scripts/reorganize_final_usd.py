#!/usr/bin/env python3
"""Reorganize the final terrain USD under one clean /World hierarchy.

Run with Isaac Sim's python.sh because the USD Python bindings are supplied by
Isaac Sim:

    /path/to/isaac-sim/python.sh scripts/reorganize_final_usd.py
"""

from pathlib import Path
import shutil
import sys

from isaacsim import SimulationApp


simulation_app = SimulationApp({"headless": True})

from pxr import Sdf, Usd, UsdGeom, UsdPhysics


PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_USD = PROJECT_ROOT / "assets/ROS_terrain/testing_warthog.usd"

WORLD = Sdf.Path("/World")
PHYSICS_SCENE = Sdf.Path("/World/physicScene")


def _move(stage: Usd.Stage, source: str, destination: str) -> bool:
    source_path = Sdf.Path(source)
    if not stage.GetPrimAtPath(source_path).IsValid():
        return False
    if stage.GetPrimAtPath(destination).IsValid():
        raise RuntimeError(f"Destination already exists: {destination}")

    editor = Usd.NamespaceEditor(stage)
    if not editor.MovePrimAtPath(source_path, Sdf.Path(destination)):
        raise RuntimeError(f"Unable to queue namespace move: {source} -> {destination}")
    can_apply = editor.CanApplyEdits()
    if not can_apply:
        raise RuntimeError(
            f"Unable to apply namespace move {source} -> {destination}: {can_apply}"
        )
    if not editor.ApplyEdits():
        raise RuntimeError(f"Namespace move failed: {source} -> {destination}")
    print(f"Moved {source} -> {destination}")
    return True


def reorganize(usd_path: Path) -> None:
    usd_path = usd_path.resolve()
    if not usd_path.is_file():
        raise FileNotFoundError(f"USD not found: {usd_path}")

    stage = Usd.Stage.Open(str(usd_path), load=Usd.Stage.LoadAll)
    if stage is None:
        raise RuntimeError(f"Unable to open USD: {usd_path}")

    legacy_paths = (
        "/root",
        "/Render",
        "/Looks",
        "/Graphs",
        "/Viewport_Measure",
        "/CollisionGroup",
        "/CollisionGroup_01",
        "/World/DomeLight",
        "/World/SunLight",
    )
    has_legacy_content = any(stage.GetPrimAtPath(path).IsValid() for path in legacy_paths)
    backup_path = usd_path.with_name(f"{usd_path.stem}.pre_hierarchy{usd_path.suffix}")
    if has_legacy_content and not backup_path.exists():
        shutil.copy2(usd_path, backup_path)
        print(f"Backup: {backup_path}")

    world = UsdGeom.Xform.Define(stage, WORLD)
    stage.SetDefaultPrim(world.GetPrim())
    stage.DefinePrim("/World/environment", "Scope")
    UsdGeom.Xform.Define(stage, "/World/environment/terrain")
    stage.DefinePrim("/World/Robots", "Scope")
    stage.DefinePrim("/World/light", "Scope")
    UsdPhysics.Scene.Define(stage, PHYSICS_SCENE)
    stage.DefinePrim(f"{PHYSICS_SCENE}/CollisionGroups", "Scope")

    moves = (
        ("/root", "/World/environment/terrain/meshes"),
        ("/Render", "/World/environment/render"),
        ("/Viewport_Measure", "/World/environment/viewportMeasure"),
        ("/Looks", "/World/materials"),
        ("/Graphs", "/World/ROS2"),
        ("/CollisionGroup", "/World/physicScene/CollisionGroups/CollisionGroup"),
        (
            "/CollisionGroup_01",
            "/World/physicScene/CollisionGroups/CollisionGroup_01",
        ),
        ("/World/DomeLight", "/World/light/DomeLight"),
        ("/World/SunLight", "/World/light/SunLight"),
    )
    for source, destination in moves:
        _move(stage, source, destination)

    meshes_path = "/World/environment/terrain/meshes"
    split_paths = (
        (f"{meshes_path}/_km_crevasse", "/World/environment/terrain/Crevasse"),
        (f"{meshes_path}/_km_visual", "/World/environment/terrain/Visual"),
        (f"{meshes_path}/_km_surface", "/World/environment/terrain/Surface"),
    )
    if stage.GetPrimAtPath(meshes_path).IsValid():
        split_backup_path = usd_path.with_name(
            f"{usd_path.stem}.pre_split{usd_path.suffix}"
        )
        if not split_backup_path.exists():
            shutil.copy2(usd_path, split_backup_path)
            print(f"Split backup: {split_backup_path}")
        for source, destination in split_paths:
            _move(stage, source, destination)
        stage.RemovePrim(meshes_path)

    stage.DefinePrim("/World/materials", "Scope")
    stage.DefinePrim("/World/ROS2", "Scope")
    world.GetPrim().SetChildrenReorder(
        ["physicScene", "environment", "Robots", "ROS2", "materials", "light"]
    )
    stage.SetDefaultPrim(world.GetPrim())
    stage.GetRootLayer().Save()

    expected_children = {
        "physicScene",
        "environment",
        "Robots",
        "ROS2",
        "materials",
        "light",
    }
    actual_children = {prim.GetName() for prim in world.GetPrim().GetChildren()}
    missing = expected_children - actual_children
    if missing:
        raise RuntimeError(f"Organized USD is missing /World children: {sorted(missing)}")
    unexpected_roots = [
        str(prim.GetPath())
        for prim in stage.GetPseudoRoot().GetChildren()
        if prim.GetPath() != WORLD
    ]
    if unexpected_roots:
        raise RuntimeError(f"Unexpected root prims remain: {unexpected_roots}")

    terrain_children = {
        prim.GetName()
        for prim in stage.GetPrimAtPath("/World/environment/terrain").GetChildren()
    }
    expected_terrain_children = {"Crevasse", "Visual", "Surface"}
    if not expected_terrain_children <= terrain_children:
        raise RuntimeError(
            "Terrain is missing independent components: "
            f"{sorted(expected_terrain_children - terrain_children)}"
        )

    print(f"Saved: {usd_path}")
    print("/World")
    for child_name in (
        "physicScene",
        "environment",
        "Robots",
        "ROS2",
        "materials",
        "light",
    ):
        print(f"  /World/{child_name}")
    print("  /World/environment/terrain/{Crevasse, Visual, Surface}")


def main() -> int:
    try:
        usd_path = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_USD
        reorganize(usd_path)
        return 0
    except Exception as error:
        print(f"USD hierarchy reorganization failed: {error}", file=sys.stderr)
        return 1
    finally:
        simulation_app.close()


if __name__ == "__main__":
    raise SystemExit(main())
