from scripts.crevasse_geometry import (
    boundary_loops,
    convex_hull,
    in_buffered_crevasse,
    merge_components_by_xy_gap,
    mesh_components,
    point_to_segment_distance,
    steep_face_components,
)


def test_boundary_loops_extracts_the_outer_square_boundary():
    loops = boundary_loops([3, 3], [0, 1, 2, 0, 2, 3])
    assert len(loops) == 1
    assert set(loops[0]) == {0, 1, 2, 3}


def test_buffered_crevasse_contains_inside_and_three_metre_margin():
    square = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
    assert in_buffered_crevasse((5.0, 5.0), [square], 3.0)
    assert in_buffered_crevasse((12.9, 5.0), [square], 3.0)
    assert not in_buffered_crevasse((13.1, 5.0), [square], 3.0)
    assert point_to_segment_distance((5.0, 3.0), (0.0, 0.0), (10.0, 0.0)) == 3.0


def test_component_hulls_remain_independent():
    components = mesh_components([3, 3], [0, 1, 2, 3, 4, 5])
    assert {frozenset(component) for component in components} == {
        frozenset({0, 1, 2}),
        frozenset({3, 4, 5}),
    }
    assert convex_hull([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.5, 0.5)]) == [
        (0.0, 0.0),
        (1.0, 0.0),
        (1.0, 1.0),
    ]


def test_steep_face_components_excludes_flat_ground_faces():
    points = [
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (2.0, 0.0, 0.0),
        (2.0, 0.0, 1.0),
        (2.0, 1.0, 0.0),
    ]
    components = steep_face_components(
        points, [3, 3], [0, 1, 2, 3, 4, 5], 0.2
    )
    assert components == [(set({3, 4, 5}), 1)]


def test_merge_components_by_xy_gap_combines_opposite_crevasse_walls():
    points = [
        (0.0, 0.0, 0.0),
        (2.0, 0.0, 0.0),
        (0.0, 2.0, 0.0),
        (2.5, 0.0, 0.0),
        (4.0, 0.0, 0.0),
        (2.5, 2.0, 0.0),
        (20.0, 0.0, 0.0),
        (22.0, 0.0, 0.0),
        (20.0, 2.0, 0.0),
    ]
    merged = merge_components_by_xy_gap(
        [{0, 1, 2}, {3, 4, 5}, {6, 7, 8}], points, 1.0
    )
    assert {frozenset(component) for component in merged} == {
        frozenset({0, 1, 2, 3, 4, 5}),
        frozenset({6, 7, 8}),
    }
