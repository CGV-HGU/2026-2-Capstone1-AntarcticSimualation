"""Float64 global-map coordinates with a bounded local PhysX/USD frame.

The terrain directory names are the map authority.  PhysX never stores the
50 km map coordinate: it only receives ``local = global - origin_offset``.
All values in this module are Python floats (IEEE-754 float64); no float32
coordinate is accumulated to recover a map position.
"""
from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass
class GlobalLocalFrame:
    """Bidirectional map/local conversion for coordinate-named square tiles."""

    minimum_tile_x: int
    minimum_tile_y: int
    tile_size_m: float
    global_origin_x: float
    global_origin_y: float
    # Production policy: a 1 km tile boundary is not itself a physics-origin
    # boundary.  Rebase only after a local axis exceeds 2 km, then recentre
    # that axis by 2 km.  This reduces pause frequency while keeping all live
    # PhysX coordinates far from the multi-kilometre global map coordinates.
    rebase_trigger_m: float = 2000.0
    rebase_grid_m: float = 2000.0

    def __post_init__(self) -> None:
        if self.tile_size_m <= 0.0:
            raise ValueError("tile_size_m must be positive")
        if self.rebase_trigger_m <= 0.0:
            raise ValueError("rebase_trigger_m must be positive")
        if self.rebase_grid_m <= 0.0 or self.rebase_grid_m > self.rebase_trigger_m:
            raise ValueError("rebase_grid_m must be positive and no greater than rebase_trigger_m")

    def tile_global_origin(self, tile_x: int, tile_y: int) -> tuple[float, float]:
        return (
            (tile_x - self.minimum_tile_x) * self.tile_size_m,
            (tile_y - self.minimum_tile_y) * self.tile_size_m,
        )

    def tile_to_global(self, tile_x: int, tile_y: int, intra_x: float, intra_y: float) -> tuple[float, float]:
        origin_x, origin_y = self.tile_global_origin(tile_x, tile_y)
        return origin_x + float(intra_x), origin_y + float(intra_y)

    def global_to_tile(self, global_x: float, global_y: float) -> tuple[int, int, float, float]:
        tile_x = self.minimum_tile_x + math.floor(float(global_x) / self.tile_size_m)
        tile_y = self.minimum_tile_y + math.floor(float(global_y) / self.tile_size_m)
        origin_x, origin_y = self.tile_global_origin(tile_x, tile_y)
        return tile_x, tile_y, float(global_x) - origin_x, float(global_y) - origin_y

    def global_to_local(self, global_x: float, global_y: float) -> tuple[float, float]:
        return float(global_x) - self.global_origin_x, float(global_y) - self.global_origin_y

    def local_to_global(self, local_x: float, local_y: float) -> tuple[float, float]:
        return float(local_x) + self.global_origin_x, float(local_y) + self.global_origin_y

    def tile_local_origin(self, tile_x: int, tile_y: int) -> tuple[float, float]:
        global_x, global_y = self.tile_global_origin(tile_x, tile_y)
        return self.global_to_local(global_x, global_y)

    def rebase_delta_for_local(self, local_x: float, local_y: float) -> tuple[float, float]:
        """Return a grid-aligned PhysX shift, or zero when already local.

        Each axis is considered independently.  A start location anywhere
        inside its origin tile remains within about one kilometre, while every
        subsequent shift moves the rover back near the local origin without
        changing the reconstructed global coordinate.
        """
        def axis(value: float) -> float:
            if abs(value) <= self.rebase_trigger_m:
                return 0.0
            magnitude = math.floor(abs(value) / self.rebase_grid_m) * self.rebase_grid_m
            return math.copysign(max(self.rebase_grid_m, magnitude), value)
        return axis(float(local_x)), axis(float(local_y))

    def commit_rebase(self, delta_x: float, delta_y: float) -> None:
        self.global_origin_x += float(delta_x)
        self.global_origin_y += float(delta_y)

