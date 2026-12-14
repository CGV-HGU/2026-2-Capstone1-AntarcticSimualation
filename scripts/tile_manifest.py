"""Validate and resolve the coordinate-named terrain tile asset set."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import math
import re


_TILE_NAME = re.compile(r"^x(?P<x>\d{4})_y(?P<y>\d{4})$")
# The crevasse-bearing visual surface is rendered from startup.
VISUAL_FILE = "visual_mesh.usdc"
COLLISION_FILE = "collision_mesh.usdc"
CONTAINERS_FILE = "container_mesh.usdc"


@dataclass(frozen=True)
class TerrainTile:
    """One valid terrain tile and its optional container asset."""

    x: int
    y: int
    directory: Path
    visual_path: Path
    collision_path: Path
    containers_path: Path | None

    @property
    def name(self) -> str:
        return f"x{self.x:04d}_y{self.y:04d}"


def scan_tiles(root: Path) -> dict[tuple[int, int], TerrainTile]:
    """Return every valid coordinate tile, rejecting incomplete tile folders."""
    if not root.is_dir():
        raise FileNotFoundError(f"Tile root does not exist: {root}")
    tiles: dict[tuple[int, int], TerrainTile] = {}
    for directory in sorted(root.iterdir()):
        if not directory.is_dir():
            continue
        match = _TILE_NAME.fullmatch(directory.name)
        if match is None:
            continue
        x, y = int(match["x"]), int(match["y"])
        visual_path = directory / VISUAL_FILE
        collision_path = directory / COLLISION_FILE
        missing = [
            str(path.name)
            for path in (visual_path, collision_path)
            if not path.is_file()
        ]
        if missing:
            raise ValueError(f"Incomplete tile {directory.name}: missing {', '.join(missing)}")
        key = (x, y)
        if key in tiles:
            raise ValueError(f"Duplicate tile coordinate: {directory.name}")
        containers_path = directory / CONTAINERS_FILE
        tiles[key] = TerrainTile(
            x=x,
            y=y,
            directory=directory,
            visual_path=visual_path,
            collision_path=collision_path,
            containers_path=containers_path if containers_path.is_file() else None,
        )
    if not tiles:
        raise ValueError(f"No x0001_y0001-style tiles found in {root}")
    return tiles


def window_tiles(
    tiles: dict[tuple[int, int], TerrainTile],
    origin_x: int,
    origin_y: int,
    width: int = 3,
) -> tuple[TerrainTile, ...]:
    """Return a complete lower-left-origin square window of terrain tiles."""
    if width <= 0:
        raise ValueError("window width must be positive")
    required = [
        (x, y)
        for y in range(origin_y, origin_y + width)
        for x in range(origin_x, origin_x + width)
    ]
    missing = [f"x{x:04d}_y{y:04d}" for x, y in required if (x, y) not in tiles]
    if missing:
        raise ValueError(f"Tile window is incomplete: {', '.join(missing)}")
    return tuple(tiles[key] for key in required)


def tile_index_for_position(
    *,
    world_x: float,
    world_y: float,
    stream_start_x: int,
    stream_start_y: int,
    tile_size_m: float,
) -> tuple[int, int]:
    """Return the coordinate-named tile containing a world XY position."""
    if tile_size_m <= 0:
        raise ValueError("tile_size_m must be positive")
    return (
        stream_start_x + int(world_x // tile_size_m),
        stream_start_y + int(world_y // tile_size_m),
    )


def circle_centered_tile_keys(
    tiles: dict[tuple[int, int], TerrainTile],
    *,
    world_x: float,
    world_y: float,
    radius_m: float,
    tile_size_m: float,
    stream_start_x: int,
    stream_start_y: int,
) -> set[tuple[int, int]]:
    """Return tiles whose centre point lies within an XY circle."""
    if radius_m <= 0.0 or tile_size_m <= 0.0:
        raise ValueError("circle radius and tile size must be positive")
    minimum_x = min(x for x, _ in tiles)
    minimum_y = min(y for _, y in tiles)
    maximum_x = max(x for x, _ in tiles)
    maximum_y = max(y for _, y in tiles)
    reach = math.ceil(radius_m / tile_size_m) + 1
    centre_x = stream_start_x + math.floor(world_x / tile_size_m)
    centre_y = stream_start_y + math.floor(world_y / tile_size_m)
    keys: set[tuple[int, int]] = set()
    for y in range(max(minimum_y, centre_y - reach), min(maximum_y, centre_y + reach) + 1):
        y_center = (y - stream_start_y + 0.5) * tile_size_m
        for x in range(max(minimum_x, centre_x - reach), min(maximum_x, centre_x + reach) + 1):
            if (x, y) not in tiles:
                continue
            x_center = (x - stream_start_x + 0.5) * tile_size_m
            if math.hypot(x_center - world_x, y_center - world_y) <= radius_m:
                keys.add((x, y))
    return keys


def centered_window_origin(
    *,
    center_x: int,
    center_y: int,
    stream_start_x: int,
    stream_start_y: int,
    stream_width: int,
    window_width: int = 3,
    stream_height: int | None = None,
) -> tuple[int, int]:
    """Return a clamped odd-sized visual window centered on a tile.

    ``stream_height`` defaults to ``stream_width`` for compatibility with the
    original square map.  Rectangular maps can provide it explicitly.
    """
    stream_height = stream_width if stream_height is None else stream_height
    if (
        window_width <= 0
        or window_width % 2 == 0
        or window_width > stream_width
        or window_width > stream_height
    ):
        raise ValueError("window width must be odd and fit inside the stream")
    half = window_width // 2
    last_x = stream_start_x + stream_width - window_width
    last_y = stream_start_y + stream_height - window_width
    return (
        min(max(center_x - half, stream_start_x), last_x),
        min(max(center_y - half, stream_start_y), last_y),
    )


def window_keys(origin: tuple[int, int], width: int) -> set[tuple[int, int]]:
    """Return all tile coordinates in a lower-left-origin square window."""
    if width <= 0:
        raise ValueError("window width must be positive")
    return {
        (x, y)
        for y in range(origin[1], origin[1] + width)
        for x in range(origin[0], origin[0] + width)
    }


def collision_window_origin_for_position(
    *,
    world_x: float,
    world_y: float,
    current_origin_x: int,
    current_origin_y: int,
    stream_start_x: int,
    stream_start_y: int,
    stream_width: int,
    collision_width: int,
    tile_size_m: float,
    prefetch_m: float,
    stream_height: int | None = None,
) -> tuple[int, int]:
    """Move the collision window before the robot reaches an inactive edge."""
    stream_height = stream_width if stream_height is None else stream_height
    if tile_size_m <= 0 or not 0 < prefetch_m < tile_size_m:
        raise ValueError("prefetch distance must be within one tile")
    last_x = stream_start_x + stream_width - collision_width
    last_y = stream_start_y + stream_height - collision_width
    margin = prefetch_m / tile_size_m
    coordinate_x = stream_start_x + world_x / tile_size_m
    coordinate_y = stream_start_y + world_y / tile_size_m

    def shift(coordinate: float, origin: int, minimum: int, maximum: int) -> int:
        if coordinate < origin + margin and origin > minimum:
            return origin - 1
        if coordinate > origin + collision_width - margin and origin < maximum:
            return origin + 1
        return origin

    return (
        shift(coordinate_x, current_origin_x, stream_start_x, last_x),
        shift(coordinate_y, current_origin_y, stream_start_y, last_y),
    )


def collision_window_origin(
    *,
    robot_tile_x: int,
    robot_tile_y: int,
    stream_start_x: int,
    stream_start_y: int,
    stream_width: int,
    collision_width: int,
    stream_height: int | None = None,
) -> tuple[int, int]:
    """Return the lower-left collision window that contains the robot tile.

    At a loaded-map edge the window is clamped inward, so a full collision
    window remains available instead of enabling a partial edge strip.
    """
    stream_height = stream_width if stream_height is None else stream_height
    if (
        stream_width <= 0
        or stream_height <= 0
        or not 0 < collision_width <= stream_width
        or collision_width > stream_height
    ):
        raise ValueError("collision window width must fit inside stream window")
    last_x = stream_start_x + stream_width - collision_width
    last_y = stream_start_y + stream_height - collision_width
    return (
        min(max(robot_tile_x, stream_start_x), last_x),
        min(max(robot_tile_y, stream_start_y), last_y),
    )
