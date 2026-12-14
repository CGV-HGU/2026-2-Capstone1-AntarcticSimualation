#!/usr/bin/env python3
"""Read-only audit of the authored Warthog USD physics configuration.

Run with Isaac Sim's python.sh.  It deliberately does not create a terrain,
robot controller, sensor, or physics simulation; it only prints authored USD
schemas and attributes so drivetrain changes can be compared to the source.
"""

from pathlib import Path

from isaacsim import SimulationApp


simulation_app = SimulationApp({"headless": True, "disable_viewport_updates": True})

from pxr import Usd, UsdGeom, UsdPhysics


ROOT = Path(__file__).resolve().parents[1]
ASSET = ROOT / "assets/warthog/warthog.usd"
WHEEL_JOINTS = {
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
}
DIFF_JOINTS = {"left_diff_unit_joint", "right_diff_unit_joint"}


def _value(prim: Usd.Prim, name: str):
    attr = prim.GetAttribute(name)
    return attr.Get() if attr.IsValid() else None


def _print_joint(prim: Usd.Prim) -> None:
    print(f"JOINT {prim.GetPath()} type={prim.GetTypeName()} schemas={prim.GetAppliedSchemas()}")
    for name in (
        "physics:axis", "physics:lowerLimit", "physics:upperLimit",
        "physics:localPos0", "physics:localPos1", "physics:localRot0", "physics:localRot1",
        "drive:angular:physics:targetPosition", "drive:angular:physics:targetVelocity",
        "drive:angular:physics:stiffness", "drive:angular:physics:damping",
        "drive:angular:physics:maxForce", "drive:angular:physics:type",
    ):
        value = _value(prim, name)
        if value is not None:
            print(f"  {name}={value}")


def _print_wheel_link(prim: Usd.Prim) -> None:
    print(f"WHEEL_LINK {prim.GetPath()} schemas={prim.GetAppliedSchemas()}")
    for name in ("physics:mass", "physics:diagonalInertia", "physics:centerOfMass"):
        value = _value(prim, name)
        if value is not None:
            print(f"  {name}={value}")
    for descendant in Usd.PrimRange(prim):
        if not descendant.HasAPI(UsdPhysics.CollisionAPI):
            continue
        print(f"  COLLIDER {descendant.GetPath()} type={descendant.GetTypeName()} schemas={descendant.GetAppliedSchemas()}")
        if descendant.IsA(UsdGeom.Cylinder):
            cylinder = UsdGeom.Cylinder(descendant)
            print(
                "    cylinder "
                f"axis={cylinder.GetAxisAttr().Get()} radius={cylinder.GetRadiusAttr().Get()} "
                f"height={cylinder.GetHeightAttr().Get()}"
            )
        for name in ("physics:collisionEnabled", "physxCollision:approximation"):
            value = _value(descendant, name)
            if value is not None:
                print(f"    {name}={value}")


def main() -> None:
    stage = Usd.Stage.Open(str(ASSET))
    if stage is None:
        raise RuntimeError(f"Unable to open {ASSET}")
    print(f"ASSET {ASSET}")
    print(f"DEFAULT_PRIM {stage.GetDefaultPrim().GetPath()}")
    for prim in Usd.PrimRange(stage.GetPseudoRoot()):
        if prim.GetName() in WHEEL_JOINTS | DIFF_JOINTS:
            _print_joint(prim)
        elif prim.GetName() in {name.removesuffix("_joint") + "_link" for name in WHEEL_JOINTS}:
            _print_wheel_link(prim)


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()
