from pathlib import Path

from scripts.tile_manifest import (
    circle_centered_tile_keys,
    centered_window_origin,
    collision_window_origin,
    collision_window_origin_for_position,
    scan_tiles,
    tile_index_for_position,
    window_keys,
    window_tiles,
)


TILE_ROOT = Path("tile_stream_50km")


def test_tile_set_contains_the_full_coordinate_grid():
    tiles = scan_tiles(TILE_ROOT)
    x_indices = sorted({x for x, _ in tiles})
    y_indices = sorted({y for _, y in tiles})
    assert x_indices[0] == 1
    assert y_indices[0] == 1
    assert x_indices[-1] >= 10
    assert y_indices[-1] >= 50
    assert set(tiles) == {(x, y) for x in x_indices for y in y_indices}
    assert len(tiles) == len(x_indices) * len(y_indices)


def test_square_window_utility_can_select_the_lower_left_five_by_five_grid():
    tiles = scan_tiles(TILE_ROOT)
    window = window_tiles(tiles, 1, 1, 5)
    assert len(window) == 25
    assert [(tile.x, tile.y) for tile in window] == [
        (x, y) for y in range(1, 6) for x in range(1, 6)
    ]
    assert all(tile.visual_path.name == "visual_mesh.usdc" for tile in window)
    assert all(tile.collision_path.name == "collision_mesh.usdc" for tile in window)
    assert any(tile.containers_path is None for tile in window)


def test_square_window_utility_is_available_at_the_upper_right_map_edge():
    tiles = scan_tiles(TILE_ROOT)
    maximum_x = max(x for x, _ in tiles)
    maximum_y = max(y for _, y in tiles)
    window = window_tiles(tiles, maximum_x - 4, maximum_y - 4, 5)
    assert len(window) == 25
    assert [(tile.x, tile.y) for tile in window] == [
        (x, y)
        for y in range(maximum_y - 4, maximum_y + 1)
        for x in range(maximum_x - 4, maximum_x + 1)
    ]


def test_square_window_utility_adds_the_next_outer_five_tile_strip():
    common = dict(
        stream_start_x=1, stream_start_y=1, stream_width=10, window_width=5
    )
    current_origin = centered_window_origin(center_x=4, center_y=4, **common)
    next_origin = centered_window_origin(center_x=5, center_y=4, **common)
    assert current_origin == (2, 2)
    assert next_origin == (3, 2)
    assert window_keys(next_origin, 5).difference(window_keys(current_origin, 5)) == {
        (7, 2), (7, 3), (7, 4), (7, 5), (7, 6)
    }
    assert tile_index_for_position(
        world_x=2999.9,
        world_y=150.0,
        stream_start_x=1,
        stream_start_y=1,
        tile_size_m=1000.0,
    ) == (3, 1)
    assert tile_index_for_position(
        world_x=3000.0,
        world_y=150.0,
        stream_start_x=1,
        stream_start_y=1,
        tile_size_m=1000.0,
    ) == (4, 1)


def test_windows_clamp_independently_on_a_rectangular_tile_map():
    visual_common = dict(
        stream_start_x=1,
        stream_start_y=1,
        stream_width=10,
        stream_height=50,
        window_width=5,
    )
    assert centered_window_origin(center_x=10, center_y=50, **visual_common) == (6, 46)

    collision_common = dict(
        stream_start_x=1,
        stream_start_y=1,
        stream_width=10,
        stream_height=50,
        collision_width=2,
    )
    assert collision_window_origin(robot_tile_x=10, robot_tile_y=50, **collision_common) == (9, 49)


def test_robot_centred_circle_selects_a_diamond_smaller_than_five_by_five():
    tiles = scan_tiles(TILE_ROOT)
    keys = circle_centered_tile_keys(
        tiles,
        world_x=2500.0,
        world_y=2500.0,
        radius_m=2200.0,
        tile_size_m=1000.0,
        stream_start_x=1,
        stream_start_y=1,
    )
    assert len(keys) == 13
    assert (3, 3) in keys
    assert (1, 1) not in keys
    assert (5, 5) not in keys


def test_collision_window_follows_robot_and_clamps_at_loaded_edges():
    common = dict(
        stream_start_x=1, stream_start_y=1, stream_width=3, collision_width=2
    )
    assert collision_window_origin(robot_tile_x=2, robot_tile_y=2, **common) == (2, 2)
    assert collision_window_origin(robot_tile_x=1, robot_tile_y=2, **common) == (1, 2)
    assert collision_window_origin(robot_tile_x=3, robot_tile_y=3, **common) == (2, 2)
    assert collision_window_origin(robot_tile_x=0, robot_tile_y=4, **common) == (1, 2)


def test_collision_window_prefetches_before_an_inactive_edge():
    common = dict(
        stream_start_x=1, stream_start_y=1, stream_width=3,
        collision_width=2, tile_size_m=1000.0, prefetch_m=150.0
    )
    assert collision_window_origin_for_position(
        world_x=1149.0, world_y=1525.0, current_origin_x=2, current_origin_y=2, **common
    ) == (1, 2)
    assert collision_window_origin_for_position(
        world_x=1151.0, world_y=1525.0, current_origin_x=2, current_origin_y=2, **common
    ) == (2, 2)
    assert collision_window_origin_for_position(
        world_x=1851.0, world_y=1525.0, current_origin_x=1, current_origin_y=2, **common
    ) == (2, 2)
    extended = {**common, "stream_width": 10}
    assert collision_window_origin_for_position(
        world_x=2851.0, world_y=1525.0, current_origin_x=2, current_origin_y=2, **extended
    ) == (3, 2)


def test_tile_stream_runtime_is_separate_from_the_existing_runtime():
    source = Path("scripts/tile_stream_warthog_ros2.py").read_text()
    launcher = Path("scripts/run_tile_stream.sh").read_text()
    assert "_BASE_LOAD_TERRAIN = runtime._load_terrain" in source
    assert "circle_centered_tile_keys(" in source
    assert "visual_mesh.usdc" in Path("scripts/tile_manifest.py").read_text()
    assert "tile_stream_warthog_ros2.py" in launcher
    assert "tile_stream_collision_window_width" in source
    assert "CollisionTileWindow" in source
    assert "tile_index_for_position" in source
    assert "tile_stream_collision_prefetch_m" in source
    assert "Tile collision window moved" in source
    assert "Tile visual circle load" in source
    assert "_ensure_tile_snow_pbr" in source
    assert "displacment snow_BaseColor.jpg" in source
    assert "displacment snow_Normal.jpg" in source
    assert "detail_normalmap_texture" in source
    assert "reflection_roughness_constant" in source
    assert 'stage.GetPrimAtPath("/World/materials/TerrainOmniPBR")' not in source
    assert "Tile visual circle unload" in source
    assert "Collision safety load" in source
    assert "UsdGeom.Imageable(root).MakeVisible()" in source
    assert "visual_y = 0.0" in source
    assert "mount_z = -0.07" in source
    assert "no CollisionAPI or RigidBody" in source
    assert "sensor:visualOnly" in source
    assert "_draw_perspective_overlay" not in source
