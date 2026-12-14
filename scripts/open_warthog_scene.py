#!/usr/bin/env python3
"""Open the Warthog experiment scene in Isaac Sim and frame the robot."""

from __future__ import annotations

from pathlib import Path
import sys

from isaacsim import SimulationApp


HEADLESS_CHECK = "--headless-check" in sys.argv
if HEADLESS_CHECK:
    sys.argv.remove("--headless-check")

PROJECT_ROOT = Path(__file__).resolve().parents[1]
SCENE_PATH = PROJECT_ROOT / "assets/ROS_terrain/testing_warthog.usd"
WARTHOG_PATH = "/World/Robots/Warthog"
TARGET = [211.737, 947.251, 183.27]
EYE = [199.737, 935.251, 190.77]

if not SCENE_PATH.is_file():
    raise FileNotFoundError(f"Warthog scene not found: {SCENE_PATH}")

simulation_app = SimulationApp(
    {
        "headless": HEADLESS_CHECK,
        "open_usd": str(SCENE_PATH),
        "create_new_stage": False,
        "renderer": "RaytracedLighting",
    }
)

import omni.usd


def main() -> int:
    try:
        usd_context = omni.usd.get_context()
        while usd_context.get_stage_loading_status()[2] > 0:
            if not simulation_app.is_running():
                raise RuntimeError("Isaac Sim closed while the scene was loading")
            simulation_app.update()

        stage = usd_context.get_stage()
        if stage is None or not stage.GetPrimAtPath("/World").IsValid():
            raise RuntimeError(f"/World was not loaded from {SCENE_PATH}")
        if not stage.GetPrimAtPath(WARTHOG_PATH).IsValid():
            raise RuntimeError(f"Warthog prim was not loaded: {WARTHOG_PATH}")

        if not HEADLESS_CHECK:
            from isaacsim.core.utils.viewports import set_camera_view
            from omni.kit.viewport.utility import get_active_viewport

            viewport = get_active_viewport()
            if viewport is None:
                raise RuntimeError("Isaac Sim active viewport was not created")
            viewport.camera_path = "/OmniverseKit_Persp"
            set_camera_view(
                eye=EYE,
                target=TARGET,
                camera_prim_path="/OmniverseKit_Persp",
                viewport_api=viewport,
            )

        for _ in range(5):
            simulation_app.update()
        print(f"Opened: {SCENE_PATH}")
        print(f"Loaded prim: {WARTHOG_PATH}")

        if HEADLESS_CHECK:
            return 0
        while simulation_app.is_running():
            simulation_app.update()
        return 0
    except KeyboardInterrupt:
        return 0
    except Exception as error:
        print(f"Warthog scene launch failed: {error}", file=sys.stderr)
        return 1
    finally:
        simulation_app.close()


if __name__ == "__main__":
    raise SystemExit(main())
