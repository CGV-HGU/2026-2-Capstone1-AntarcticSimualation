"""Pure geometry helpers for framing a terrain with a top-down camera."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class FramingResult:
    camera_z: float
    near_clip: float
    far_clip: float


def calculate_top_down_framing(
    *,
    size_x: float,
    size_y: float,
    size_z: float,
    max_z: float,
    horizontal_fov: float,
    vertical_fov: float,
    margin: float,
) -> FramingResult:
    """Return camera height and clipping planes that contain all bounds."""
    if size_x <= 0 or size_y <= 0 or size_z <= 0:
        raise ValueError("terrain dimensions must be positive")
    if not 0 < horizontal_fov < math.pi:
        raise ValueError("horizontal_fov must be between zero and pi")
    if not 0 < vertical_fov < math.pi:
        raise ValueError("vertical_fov must be between zero and pi")
    if margin < 1.0:
        raise ValueError("margin must be at least 1.0")

    horizontal_distance = (size_x / 2.0) / math.tan(horizontal_fov / 2.0)
    vertical_distance = (size_y / 2.0) / math.tan(vertical_fov / 2.0)
    distance = max(horizontal_distance, vertical_distance) * margin

    return FramingResult(
        camera_z=max_z + distance,
        near_clip=max(0.01, distance * 0.01),
        far_clip=distance + size_z + max(1.0, distance * 0.10),
    )
