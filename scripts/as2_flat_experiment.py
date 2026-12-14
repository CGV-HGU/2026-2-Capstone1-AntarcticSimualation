#!/usr/bin/env python3
"""Open an isolated flat-ground preview of the imported Unitree AS2 robot."""

from __future__ import annotations

from pathlib import Path
import sys

from isaacsim import SimulationApp


PROJECT_ROOT = Path(__file__).resolve().parents[1]
AS2_USD = PROJECT_ROOT / "assets/unitree_as2/generated/as2.usd"
SCENE_USD = PROJECT_ROOT / "experiments/as2/as2_flat_preview.usda"


def main() -> None:
    headless = "--headless" in sys.argv
    app = SimulationApp({"headless": headless, "renderer": "RayTracedLighting"})
    try:
        import omni.usd
        from isaacsim.core.utils.viewports import set_camera_view
        from pxr import Gf, PhysicsSchemaTools, Sdf, UsdGeom, UsdLux, UsdPhysics

        if not AS2_USD.is_file():
            raise FileNotFoundError(
                f"AS2 USD is missing: {AS2_USD}. Run scripts/import_unitree_as2.py first."
            )

        context = omni.usd.get_context()
        context.new_stage()
        stage = context.get_stage()

        UsdGeom.Xform.Define(stage, Sdf.Path("/World"))
        UsdGeom.Xform.Define(stage, Sdf.Path("/World/Robots"))
        scene = UsdPhysics.Scene.Define(stage, Sdf.Path("/World/physicsScene"))
        scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
        scene.CreateGravityMagnitudeAttr().Set(9.81)
        PhysicsSchemaTools.addGroundPlane(
            stage,
            "/World/groundPlane",
            "Z",
            30.0,
            Gf.Vec3f(0.0, 0.0, 0.0),
            Gf.Vec3f(0.5, 0.5, 0.5),
        )
        UsdLux.DistantLight.Define(stage, Sdf.Path("/World/SunLight")).CreateIntensityAttr().Set(1000.0)
        dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/DomeLight"))
        dome.CreateIntensityAttr().Set(500.0)

        robot = UsdGeom.Xform.Define(stage, Sdf.Path("/World/Robots/AS2"))
        robot.GetPrim().GetReferences().AddReference(str(AS2_USD))
        robot.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.42))

        for _ in range(12):
            app.update()
        SCENE_USD.parent.mkdir(parents=True, exist_ok=True)
        stage.GetRootLayer().Export(str(SCENE_USD))

        if not headless:
            set_camera_view(
                eye=[2.2, -2.2, 1.3],
                target=[0.0, 0.0, 0.35],
                camera_prim_path="/OmniverseKit_Persp",
            )
        print(f"AS2 flat preview ready: {SCENE_USD}")
        print("The AS2 base is fixed for import/visual validation; no walking or ROS controller is active.")

        if headless:
            for _ in range(60):
                app.update()
        else:
            while app.is_running():
                app.update()
    finally:
        app.close()


if __name__ == "__main__":
    main()
