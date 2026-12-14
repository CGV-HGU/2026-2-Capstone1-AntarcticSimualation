#!/usr/bin/env python3
"""Convert the official Unitree AS2 URDF into a standalone Isaac Sim USD.

This is deliberately independent of the Warthog and tile-streaming runtime.
The source URDF and meshes are retained under ``assets/unitree_as2/source``.
"""

from __future__ import annotations

from pathlib import Path
import argparse
import sys
from xml.etree import ElementTree

from isaacsim import SimulationApp


PROJECT_ROOT = Path(__file__).resolve().parents[1]
SOURCE_URDF = PROJECT_ROOT / "assets/unitree_as2/source/urdf/as2.urdf"
FIXED_OUTPUT_USD = PROJECT_ROOT / "assets/unitree_as2/generated/as2.usd"
FIXED_ISAAC_URDF = PROJECT_ROOT / "assets/unitree_as2/generated/as2_isaac.urdf"
FREE_BASE_ROOT = PROJECT_ROOT / "assets/unitree_as2/generated/free_base"
FREE_BASE_OUTPUT_USD = FREE_BASE_ROOT / "as2.usd"
FREE_BASE_ISAAC_URDF = FREE_BASE_ROOT / "as2_isaac.urdf"


def _make_isaac_urdf(destination: Path) -> Path:
    """Remove the source-only world/floating joint, retaining an AS2 root link.

    With ``fix_base=False`` the importer turns this root link into a free-base
    PhysX articulation.  The source's explicit synthetic floating joint is
    removed because it is a URDF/MuJoCo convenience joint, not an AS2 part.
    """
    tree = ElementTree.parse(SOURCE_URDF)
    root = tree.getroot()
    for child in list(root):
        if child.tag == "link" and child.get("name") == "world":
            root.remove(child)
        elif child.tag == "joint" and child.get("name") == "floating_base_joint":
            root.remove(child)
    # The official URDF is in source/urdf.  Preserve its relative-mesh layout
    # when placing the derived file under generated/.
    for mesh in root.findall(".//mesh"):
        filename = mesh.get("filename")
        if filename and filename.startswith("../meshes/"):
            mesh.set("filename", "../source/meshes/" + filename.removeprefix("../meshes/"))
    destination.parent.mkdir(parents=True, exist_ok=True)
    tree.write(destination, encoding="utf-8", xml_declaration=True)
    return destination


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument(
        "--free-base",
        action="store_true",
        help="write a separate dynamic/free-base Articulation asset for contact tests",
    )
    args = parser.parse_args()
    headless = args.headless
    output_usd = FREE_BASE_OUTPUT_USD if args.free_base else FIXED_OUTPUT_USD
    isaac_urdf = FREE_BASE_ISAAC_URDF if args.free_base else FIXED_ISAAC_URDF
    app = SimulationApp({"headless": headless})
    try:
        import omni.kit.commands

        if not SOURCE_URDF.is_file():
            raise FileNotFoundError(f"Official AS2 URDF is missing: {SOURCE_URDF}")
        import_urdf = _make_isaac_urdf(isaac_urdf)

        output_usd.parent.mkdir(parents=True, exist_ok=True)
        ok, config = omni.kit.commands.execute("URDFCreateImportConfig")
        if not ok:
            raise RuntimeError("Isaac Sim could not create the URDF import configuration")

        # Retain all 12 articulation joints, authored inertias and colliders.
        # The default output is the original anchored visual asset.  The
        # free-base output is deliberately separate so it cannot alter that
        # preview or future policy-integration work.
        config.merge_fixed_joints = False
        config.convex_decomp = False
        config.import_inertia_tensor = True
        config.fix_base = not args.free_base
        config.distance_scale = 1.0
        config.make_default_prim = True

        ok, root_path = omni.kit.commands.execute(
            "URDFParseAndImportFile",
            urdf_path=str(import_urdf),
            import_config=config,
            dest_path=str(output_usd),
            get_articulation_root=True,
        )
        if not ok or not root_path:
            raise RuntimeError("Isaac Sim URDF import failed for Unitree AS2")

        # Allow the importer to flush authored USD layers before shutdown.
        for _ in range(8):
            app.update()
        if not output_usd.is_file():
            raise RuntimeError(f"URDF importer returned success but wrote no USD: {output_usd}")
        print(f"AS2 USD import complete: {output_usd}")
        print(f"AS2 articulation root: {root_path}")
        print(f"Isaac-only derived URDF: {import_urdf}")
        mode = "free-base PhysX articulation" if args.free_base else "fixed-base visual import"
        print(f"Mode: {mode}; no locomotion controller was added.")
    finally:
        app.close()


if __name__ == "__main__":
    main()
