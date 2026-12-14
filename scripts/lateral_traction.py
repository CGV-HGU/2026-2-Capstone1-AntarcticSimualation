"""Small, explicit lateral-velocity damper for the Warthog chassis.

PhysX material friction is isotropic.  This helper supplements it with a
bounded force that opposes only the chassis-local Y velocity.  It deliberately
does not alter the local X (drive) velocity or apply a yaw torque.
"""

from __future__ import annotations

import numpy as np


def world_lateral_axis_from_wxyz(orientation_wxyz) -> np.ndarray:
    """Return the unit world direction of the body's local lateral (+Y) axis."""
    w, x, y, z = (float(value) for value in orientation_wxyz)
    axis = np.array(
        (
            2.0 * (x * y - w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z + w * x),
        ),
        dtype=float,
    )
    length = float(np.linalg.norm(axis))
    if length <= 1e-9:
        raise ValueError("orientation has no usable lateral axis")
    return axis / length


def bounded_lateral_damping_force(
    linear_velocity_world,
    orientation_wxyz,
    damping_ns_per_m: float,
    max_force_newtons: float,
) -> tuple[np.ndarray, float]:
    """Return force and local lateral speed for a viscous, bounded damper."""
    lateral_axis = world_lateral_axis_from_wxyz(orientation_wxyz)
    lateral_speed = float(np.dot(np.asarray(linear_velocity_world, dtype=float), lateral_axis))
    magnitude = min(abs(lateral_speed) * damping_ns_per_m, max_force_newtons)
    return -np.copysign(magnitude, lateral_speed) * lateral_axis, lateral_speed
