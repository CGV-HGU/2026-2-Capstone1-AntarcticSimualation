#!/usr/bin/env python3
"""Unmodified Warthog-USD drivetrain reproduction test.

The scene contains only Isaac Sim's default ground plane and a reference to
the packaged Warthog USD.  It intentionally performs no project-specific
collider, material, drive, tile, ROS, or sensor setup.
"""

from __future__ import annotations

import csv
from datetime import datetime
import math
from pathlib import Path

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import numpy as np
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage


ASSET = Path(__file__).resolve().parents[1] / "assets/warthog/warthog.usd"
ROOT = "/World/CleanWarthog"
JOINTS = (
    "front_left_wheel_joint", "front_right_wheel_joint",
    "rear_left_wheel_joint", "rear_right_wheel_joint",
)


def yaw(q) -> float:
    w, x, y, z = (float(v) for v in q)
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def main() -> int:
    world = World(stage_units_in_meters=1.0, physics_dt=1 / 60, rendering_dt=1 / 60)
    world.scene.add_default_ground_plane()
    add_reference_to_stage(str(ASSET), ROOT)
    for _ in range(60):
        app.update()
    robot = SingleArticulation(f"{ROOT}/base_link", name="clean_warthog")
    world.scene.add(robot)
    world.reset()
    robot.initialize()
    robot.set_world_pose(np.array([0.0, 0.0, 0.75]), np.array([1.0, 0.0, 0.0, 0.0]))
    zeros = np.zeros(4)
    indices = [robot.get_dof_index(name) for name in JOINTS]
    if any(index < 0 for index in indices):
        raise RuntimeError(f"Missing original Warthog wheel DOF: {indices}")
    rows = []
    for _ in range(180):
        robot._articulation_view.set_joint_velocity_targets(zeros, joint_indices=indices)
        world.step(render=False)
    # Bare minimum reproduction of the real fault: pivot, settle, then equal
    # wheel speeds.  No project drivetrain, terrain, or material code exists.
    for _ in range(180):
        robot._articulation_view.set_joint_velocity_targets(
            np.array([-0.85, 0.85, -0.85, 0.85]), joint_indices=indices
        )
        world.step(render=False)
    for _ in range(120):
        robot._articulation_view.set_joint_velocity_targets(zeros, joint_indices=indices)
        world.step(render=False)
    for _ in range(480):
        robot._articulation_view.set_joint_velocity_targets(np.full(4, 1.4), joint_indices=indices)
        world.step(render=False)
        position, orientation = robot.get_world_pose()
        velocity = robot.get_linear_velocity()
        joint_velocity = robot.get_joint_velocities()[indices]
        rows.append((*position, yaw(orientation), *velocity, *joint_velocity))
    out = Path(__file__).resolve().parents[1] / "outputs/clean_warthog" / datetime.now().strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    with (out / "straight.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(("x", "y", "z", "yaw", "vx", "vy", "vz", "fl", "fr", "rl", "rr"))
        writer.writerows(rows)
    start, end = rows[0], rows[-1]
    course = math.degrees(math.atan2(end[1] - start[1], end[0] - start[0]))
    heading = math.degrees(end[3])
    print(f"CLEAN_RESULT csv={out / 'straight.csv'} course={course:.2f} heading={heading:.2f}", flush=True)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    finally:
        app.close()
