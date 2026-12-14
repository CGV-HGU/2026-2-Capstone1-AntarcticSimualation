"""Pure-Python geometry helpers shared by the USD exporter and ROS detector."""

from __future__ import annotations

from collections import defaultdict
from math import hypot
from typing import Iterable, Sequence


Point2 = tuple[float, float]


def merge_components_by_xy_gap(
    components: Sequence[set[int]],
    points: Sequence[Sequence[float]],
    max_gap_m: float,
) -> list[set[int]]:
    """Merge disconnected wall components that share one XY footprint."""
    if max_gap_m < 0:
        raise ValueError("max_gap_m must be non-negative")

    def bounds(component: set[int]) -> tuple[float, float, float, float]:
        xs = [float(points[index][0]) for index in component]
        ys = [float(points[index][1]) for index in component]
        return min(xs), max(xs), min(ys), max(ys)

    def gap(first: tuple[float, float, float, float], second: tuple[float, float, float, float]) -> float:
        dx = max(0.0, first[0] - second[1], second[0] - first[1])
        dy = max(0.0, first[2] - second[3], second[2] - first[3])
        return hypot(dx, dy)

    parent = list(range(len(components)))

    def find(index: int) -> int:
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    def join(first: int, second: int) -> None:
        first_root, second_root = find(first), find(second)
        if first_root != second_root:
            parent[second_root] = first_root

    boxes = [bounds(component) for component in components]
    for first in range(len(components)):
        for second in range(first + 1, len(components)):
            if gap(boxes[first], boxes[second]) <= max_gap_m:
                join(first, second)
    groups: dict[int, set[int]] = defaultdict(set)
    for index, component in enumerate(components):
        groups[find(index)].update(component)
    return sorted(groups.values(), key=lambda component: min(component))


def boundary_loops(
    face_vertex_counts: Sequence[int], face_vertex_indices: Sequence[int]
) -> list[list[int]]:
    """Return closed vertex-index loops for the boundary edges of a mesh."""
    edge_counts: dict[tuple[int, int], int] = defaultdict(int)
    cursor = 0
    for count in face_vertex_counts:
        face = face_vertex_indices[cursor : cursor + count]
        cursor += count
        for index, start in enumerate(face):
            end = face[(index + 1) % count]
            edge_counts[tuple(sorted((start, end)))] += 1

    remaining = {
        edge for edge, count in edge_counts.items() if count == 1 and edge[0] != edge[1]
    }
    adjacent: dict[int, set[int]] = defaultdict(set)
    for start, end in remaining:
        adjacent[start].add(end)
        adjacent[end].add(start)

    loops: list[list[int]] = []
    while remaining:
        start, current = next(iter(remaining))
        previous = start
        loop = [start, current]
        remaining.remove(tuple(sorted((start, current))))
        while current != start:
            candidates = [index for index in adjacent[current] if index != previous]
            if not candidates:
                break
            next_index = next(
                (
                    index
                    for index in candidates
                    if tuple(sorted((current, index))) in remaining
                ),
                None,
            )
            if next_index is None:
                break
            remaining.remove(tuple(sorted((current, next_index))))
            previous, current = current, next_index
            loop.append(current)
        if len(loop) >= 4 and loop[0] == loop[-1]:
            loops.append(loop[:-1])
    return loops


def mesh_components(
    face_vertex_counts: Sequence[int], face_vertex_indices: Sequence[int]
) -> list[set[int]]:
    """Return vertex sets for disconnected mesh components."""
    parent: dict[int, int] = {}

    def find(index: int) -> int:
        parent.setdefault(index, index)
        if parent[index] != index:
            parent[index] = find(parent[index])
        return parent[index]

    def join(first: int, second: int) -> None:
        first_root, second_root = find(first), find(second)
        if first_root != second_root:
            parent[second_root] = first_root

    cursor = 0
    for count in face_vertex_counts:
        face = face_vertex_indices[cursor : cursor + count]
        cursor += count
        for index in face[1:]:
            join(face[0], index)
    components: dict[int, set[int]] = defaultdict(set)
    for index in parent:
        components[find(index)].add(index)
    return list(components.values())


def convex_hull(points: Sequence[Point2]) -> list[Point2]:
    """Return the counter-clockwise convex hull of 2D points."""
    unique = sorted(set(points))
    if len(unique) <= 1:
        return unique

    def cross(origin: Point2, first: Point2, second: Point2) -> float:
        return (
            (first[0] - origin[0]) * (second[1] - origin[1])
            - (first[1] - origin[1]) * (second[0] - origin[0])
        )

    lower: list[Point2] = []
    for point in unique:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper: list[Point2] = []
    for point in reversed(unique):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return lower[:-1] + upper[:-1]


def polygon_area(polygon: Sequence[Point2]) -> float:
    """Return the unsigned area of a 2D polygon."""
    return abs(
        sum(
            start[0] * end[1] - end[0] * start[1]
            for index, start in enumerate(polygon)
            for end in [polygon[(index + 1) % len(polygon)]]
        )
        / 2.0
    )


def steep_face_components(
    points: Sequence[Sequence[float]],
    face_vertex_counts: Sequence[int],
    face_vertex_indices: Sequence[int],
    max_abs_normal_z: float,
) -> list[tuple[set[int], int]]:
    """Group connected faces whose normals are sufficiently close to vertical.

    A continuous terrain normally has normals near +Z.  Crevasse wall faces
    have a small Z normal component, so these components identify the openings
    without needing a separate Crevasse mesh.
    """
    parent: dict[int, int] = {}
    face_counts: dict[int, int] = defaultdict(int)

    def find(index: int) -> int:
        parent.setdefault(index, index)
        if parent[index] != index:
            parent[index] = find(parent[index])
        return parent[index]

    def join(first: int, second: int) -> None:
        first_root, second_root = find(first), find(second)
        if first_root != second_root:
            parent[second_root] = first_root

    cursor = 0
    selected_faces: list[list[int]] = []
    for count in face_vertex_counts:
        face = list(face_vertex_indices[cursor : cursor + count])
        cursor += count
        if len(face) < 3:
            continue
        ax, ay, az = points[face[0]]
        bx, by, bz = points[face[1]]
        cx, cy, cz = points[face[2]]
        ux, uy, uz = bx - ax, by - ay, bz - az
        vx, vy, vz = cx - ax, cy - ay, cz - az
        nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        normal_length = (nx * nx + ny * ny + nz * nz) ** 0.5
        if normal_length == 0.0 or abs(nz) / normal_length > max_abs_normal_z:
            continue
        for index in face[1:]:
            join(face[0], index)
        selected_faces.append(face)

    for face in selected_faces:
        face_counts[find(face[0])] += 1
    vertices: dict[int, set[int]] = defaultdict(set)
    for index in parent:
        vertices[find(index)].add(index)
    return [(component, face_counts[root]) for root, component in vertices.items()]


def point_in_polygon(point: Point2, polygon: Sequence[Point2]) -> bool:
    """Return whether *point* is inside a closed 2D polygon (ray casting)."""
    x, y = point
    inside = False
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        if (y0 > y) != (y1 > y):
            crossing_x = (x1 - x0) * (y - y0) / (y1 - y0) + x0
            if x < crossing_x:
                inside = not inside
    return inside


def point_to_segment_distance(point: Point2, start: Point2, end: Point2) -> float:
    """Return the Euclidean distance between a point and a finite 2D segment."""
    px, py = point
    sx, sy = start
    ex, ey = end
    dx, dy = ex - sx, ey - sy
    length_squared = dx * dx + dy * dy
    if length_squared == 0.0:
        return hypot(px - sx, py - sy)
    ratio = max(0.0, min(1.0, ((px - sx) * dx + (py - sy) * dy) / length_squared))
    return hypot(px - (sx + ratio * dx), py - (sy + ratio * dy))


def in_buffered_crevasse(point: Point2, loops: Iterable[Sequence[Point2]], radius: float) -> bool:
    """Return true inside a crevasse or within *radius* metres of its boundary."""
    for loop in loops:
        if len(loop) < 3:
            continue
        if point_in_polygon(point, loop):
            return True
        for index, start in enumerate(loop):
            end = loop[(index + 1) % len(loop)]
            if point_to_segment_distance(point, start, end) <= radius:
                return True
    return False


def sample_boundary(loop: Sequence[Point2], spacing: float) -> list[Point2]:
    """Return regularly spaced samples used to draw the buffered RViz region."""
    samples: list[Point2] = []
    for index, start in enumerate(loop):
        end = loop[(index + 1) % len(loop)]
        length = hypot(end[0] - start[0], end[1] - start[1])
        count = max(1, round(length / spacing))
        for step in range(count):
            fraction = step / count
            samples.append(
                (
                    start[0] + fraction * (end[0] - start[0]),
                    start[1] + fraction * (end[1] - start[1]),
                )
            )
    return samples
