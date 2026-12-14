"""Dependency-free lighting geometry helpers."""

import math


def sun_ray_direction(
    elevation_degrees: float, azimuth_degrees: float
) -> tuple[float, float, float]:
    """Return sunlight ray direction for elevation and clockwise-from-north azimuth."""
    elevation = math.radians(elevation_degrees)
    azimuth = math.radians(azimuth_degrees)
    horizontal = math.cos(elevation)
    return (
        -horizontal * math.sin(azimuth),
        -horizontal * math.cos(azimuth),
        -math.sin(elevation),
    )
