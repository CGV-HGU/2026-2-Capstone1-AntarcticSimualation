#!/usr/bin/env python3
"""Run the upstream scratch navigator with simulation-only configuration."""

from __future__ import annotations

import argparse
import importlib.util
import os
from pathlib import Path
import sys
import threading


PROJECT_ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--go2-ws", type=Path, required=True)
    parser.add_argument(
        "--no-vlm",
        action="store_true",
        help="Disable all remote VLM requests and use geometric goal following.",
    )
    known, navigator_args = parser.parse_known_args()
    workspace = known.go2_ws.expanduser().resolve()
    source = workspace / "scratch" / "go2_autonomous_navigator.py"
    if not source.is_file():
        raise FileNotFoundError(f"ESCAPE-Nav scratch navigator not found: {source}")

    spec = importlib.util.spec_from_file_location("escape_nav_upstream_scratch", source)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Unable to load scratch navigator: {source}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    # Keep upstream source untouched and redirect only its data/config roots.
    module.WORKSPACE_DIR = str(workspace)
    module.GOALS_YAML = os.environ.get(
        "ESCAPE_NAV_GOALS_YAML",
        str(PROJECT_ROOT / "config" / "escape_nav_warthog_goals.yaml"),
    )
    module.MAP_2D_PNG = str(PROJECT_ROOT / "outputs" / "escape_nav_warthog" / "map.png")
    module.MAP_METADATA_JSON = str(
        PROJECT_ROOT / "outputs" / "escape_nav_warthog" / "map_metadata.json"
    )
    module.EXP_ROOT = os.environ.get(
        "ESCAPE_NAV_EXP_ROOT",
        str(PROJECT_ROOT / "outputs" / "escape_nav_warthog"),
    )
    # This test has exactly one command authority: ROS 2 /cmd_vel.
    module.HAS_UNITREE_API = False
    if known.no_vlm:
        def no_vlm_decision_loop(self) -> None:
            # Keep the visual subgoal centered. The upstream 10 Hz controller
            # then follows localization heading and retains LiDAR interlocks.
            self.subgoal_u = 640
            self.subgoal_v = 500

        module.AutonomousNavigator.vlm_decision_loop = no_vlm_decision_loop
    # The upstream interactive shell defaults to starting another mission on
    # EOF.  This integration launcher intentionally runs exactly one episode.
    prompt_count = 0

    def one_episode_input(_prompt: str = "", timeout_s: float = 3.0, default: str = "1") -> str:
        del timeout_s
        nonlocal prompt_count
        prompt_count += 1
        return default if prompt_count == 1 else "q"

    module.timed_safe_input = one_episode_input

    sys.argv = [str(source), *navigator_args]
    print(f"ESCAPE-Nav scratch source: {source}", flush=True)
    print("Simulation command authority: /cmd_vel only (Sport API disabled)", flush=True)
    if known.no_vlm:
        print(
            "Navigation policy: no-VLM geometric goal following + LiDAR safety",
            flush=True,
        )
    module.main()

    # Upstream spins rclpy in a daemon thread. Its main() requests shutdown,
    # but interpreter teardown can otherwise race that thread and abort after
    # a successful mission.
    current_thread = threading.current_thread()
    for thread in threading.enumerate():
        if thread is not current_thread and thread.daemon:
            thread.join(timeout=2.0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
