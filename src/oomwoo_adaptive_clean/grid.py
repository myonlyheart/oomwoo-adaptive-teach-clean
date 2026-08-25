"""Pure NumPy grid geometry and graph helpers."""

from __future__ import annotations

from collections import deque
from math import hypot

import numpy as np

from .models import GridPoint


CARDINAL = ((1, 0), (-1, 0), (0, 1), (0, -1))


def dilate_disk(mask: np.ndarray, radius: int) -> np.ndarray:
    """Dilate a boolean mask with an inclusive Euclidean disk."""
    if radius <= 0:
        return mask.astype(bool, copy=True)
    h, w = mask.shape
    out = np.zeros_like(mask, dtype=bool)
    for dy in range(-radius, radius + 1):
        span = int(np.floor(np.sqrt(radius * radius - dy * dy)))
        sy0, sy1 = max(0, -dy), min(h, h - dy)
        dy0, dy1 = sy0 + dy, sy1 + dy
        for dx in range(-span, span + 1):
            sx0, sx1 = max(0, -dx), min(w, w - dx)
            dx0, dx1 = sx0 + dx, sx1 + dx
            out[dy0:dy1, dx0:dx1] |= mask[sy0:sy1, sx0:sx1]
    return out


def erode_disk(mask: np.ndarray, radius: int) -> np.ndarray:
    """Erode a boolean mask with a disk; outside-grid space is blocked."""
    if radius <= 0:
        return mask.astype(bool, copy=True)
    h, w = mask.shape
    out = np.ones_like(mask, dtype=bool)
    for dy in range(-radius, radius + 1):
        span = int(np.floor(np.sqrt(radius * radius - dy * dy)))
        for dx in range(-span, span + 1):
            shifted = np.zeros_like(mask, dtype=bool)
            sy0, sy1 = max(0, -dy), min(h, h - dy)
            sx0, sx1 = max(0, -dx), min(w, w - dx)
            shifted[sy0 + dy:sy1 + dy, sx0 + dx:sx1 + dx] = \
                mask[sy0:sy1, sx0:sx1]
            out &= shifted
    return out


def nearest_true(mask: np.ndarray, point: GridPoint) -> GridPoint | None:
    """Return the Euclidean-nearest true cell."""
    ys, xs = np.where(mask)
    if ys.size == 0:
        return None
    py, px = point
    index = int(np.argmin((ys - py) ** 2 + (xs - px) ** 2))
    return int(ys[index]), int(xs[index])


def flood_fill(mask: np.ndarray, start: GridPoint) -> np.ndarray:
    """Return the four-connected true component containing start."""
    h, w = mask.shape
    out = np.zeros_like(mask, dtype=bool)
    if not (0 <= start[0] < h and 0 <= start[1] < w and mask[start]):
        return out
    queue: deque[GridPoint] = deque([start])
    out[start] = True
    while queue:
        y, x = queue.popleft()
        for dy, dx in CARDINAL:
            ny, nx = y + dy, x + dx
            if (0 <= ny < h and 0 <= nx < w and mask[ny, nx]
                    and not out[ny, nx]):
                out[ny, nx] = True
                queue.append((ny, nx))
    return out


def grid_distances(mask: np.ndarray, start: GridPoint) -> np.ndarray:
    """Return four-connected shortest-path distance, -1 when unreachable."""
    h, w = mask.shape
    dist = np.full((h, w), -1, dtype=np.int32)
    if not (0 <= start[0] < h and 0 <= start[1] < w and mask[start]):
        return dist
    queue: deque[GridPoint] = deque([start])
    dist[start] = 0
    while queue:
        y, x = queue.popleft()
        next_distance = int(dist[y, x]) + 1
        for dy, dx in CARDINAL:
            ny, nx = y + dy, x + dx
            if (0 <= ny < h and 0 <= nx < w and mask[ny, nx]
                    and dist[ny, nx] < 0):
                dist[ny, nx] = next_distance
                queue.append((ny, nx))
    return dist


def shortest_path(
    mask: np.ndarray,
    start: GridPoint,
    goal: GridPoint,
) -> list[GridPoint]:
    """Return one shortest four-connected path, including both endpoints."""
    if start == goal:
        return [start] if mask[start] else []
    h, w = mask.shape
    if not (mask[start] and mask[goal]):
        return []
    queue: deque[GridPoint] = deque([start])
    parent: dict[GridPoint, GridPoint | None] = {start: None}
    while queue:
        current = queue.popleft()
        y, x = current
        for dy, dx in CARDINAL:
            nxt = y + dy, x + dx
            if (0 <= nxt[0] < h and 0 <= nxt[1] < w
                    and mask[nxt] and nxt not in parent):
                parent[nxt] = current
                if nxt == goal:
                    path = [goal]
                    node = current
                    while node is not None:
                        path.append(node)
                        node = parent[node]
                    path.reverse()
                    return path
                queue.append(nxt)
    return []


def stamp_route(
    shape: tuple[int, int],
    route: list[GridPoint],
    radius: int,
) -> np.ndarray:
    """Stamp the circular cleaning footprint along a route."""
    centers = np.zeros(shape, dtype=bool)
    for point in route:
        if 0 <= point[0] < shape[0] and 0 <= point[1] < shape[1]:
            centers[point] = True
    return dilate_disk(centers, radius)


def route_length(route: list[GridPoint], resolution_m: float = 1.0) -> float:
    """Return route length in metres (or cells when resolution is one)."""
    return sum(
        hypot(b[0] - a[0], b[1] - a[1]) * resolution_m
        for a, b in zip(route, route[1:])
    )


def revisit_ratio(route: list[GridPoint]) -> float:
    """Fraction of route samples that revisit a previously visited cell."""
    if not route:
        return 1.0
    return 1.0 - len(set(route)) / len(route)


def polygon_area(vertices: tuple[GridPoint, ...]) -> float:
    """Signed polygon area in grid-cell units."""
    area = 0.0
    for (y1, x1), (y2, x2) in zip(vertices, vertices[1:] + vertices[:1]):
        area += x1 * y2 - x2 * y1
    return 0.5 * area


def _orientation(a: GridPoint, b: GridPoint, c: GridPoint) -> int:
    value = (b[1] - a[1]) * (c[0] - a[0]) \
        - (b[0] - a[0]) * (c[1] - a[1])
    return 0 if value == 0 else (1 if value > 0 else -1)


def _on_segment(a: GridPoint, b: GridPoint, c: GridPoint) -> bool:
    return (min(a[0], c[0]) <= b[0] <= max(a[0], c[0])
            and min(a[1], c[1]) <= b[1] <= max(a[1], c[1]))


def _segments_intersect(
    a: GridPoint,
    b: GridPoint,
    c: GridPoint,
    d: GridPoint,
) -> bool:
    o1, o2 = _orientation(a, b, c), _orientation(a, b, d)
    o3, o4 = _orientation(c, d, a), _orientation(c, d, b)
    if o1 != o2 and o3 != o4:
        return True
    return ((o1 == 0 and _on_segment(a, c, b))
            or (o2 == 0 and _on_segment(a, d, b))
            or (o3 == 0 and _on_segment(c, a, d))
            or (o4 == 0 and _on_segment(c, b, d)))


def validate_polygon(
    vertices: tuple[GridPoint, ...],
    shape: tuple[int, int],
    min_area_cells: float = 25.0,
) -> tuple[bool, str]:
    """Validate bounds, area, duplicate edges, and self-intersection."""
    if len(vertices) < 3:
        return False, "boundary needs at least three vertices"
    h, w = shape
    if any(not (0 <= y < h and 0 <= x < w) for y, x in vertices):
        return False, "boundary leaves the occupancy grid"
    if len(set(vertices)) != len(vertices):
        return False, "boundary contains duplicate vertices"
    edges = list(zip(vertices, vertices[1:] + vertices[:1]))
    for i, (a, b) in enumerate(edges):
        for j, (c, d) in enumerate(edges):
            if j <= i or j == i + 1 or (i == 0 and j == len(edges) - 1):
                continue
            if _segments_intersect(a, b, c, d):
                return False, "boundary self-intersects"
    if abs(polygon_area(vertices)) < min_area_cells:
        return False, "boundary area is too small"
    return True, "ok"


def polygon_mask(
    shape: tuple[int, int],
    vertices: tuple[GridPoint, ...],
) -> np.ndarray:
    """Rasterize a polygon using cell-centre ray casting."""
    yy, xx = np.indices(shape, dtype=float)
    y = yy + 0.5
    x = xx + 0.5
    inside = np.zeros(shape, dtype=bool)
    points = vertices + vertices[:1]
    for (y1, x1), (y2, x2) in zip(points, points[1:]):
        crosses = ((y1 > y) != (y2 > y))
        x_at_y = (x2 - x1) * (y - y1) / ((y2 - y1) or 1e-12) + x1
        inside ^= crosses & (x < x_at_y)
    return inside
