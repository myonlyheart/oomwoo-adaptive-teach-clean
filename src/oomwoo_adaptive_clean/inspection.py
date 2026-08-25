"""Post-clean user inspection heatmap and bounded repeat-clean planning."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .coverage import boustrophedon_route
from .grid import dilate_disk, route_length
from .models import GridPoint


@dataclass(frozen=True)
class StrokeReceipt:
    """Auditable result of one user paint/drag gesture."""

    accepted_cells: int
    rejected_cells: int
    requested_depth: float
    maximum_depth_after: float


@dataclass
class RecleanPass:
    """One additional pass for one accumulated dirt level."""

    level: int
    speed_mps: float
    route: list[GridPoint]
    estimated_seconds: float


@dataclass
class RecleanPlan:
    """A bounded, multi-pass correction job."""

    route: list[GridPoint]
    passes: list[RecleanPass]
    estimated_seconds: float
    marked_cells: int
    maximum_depth: float
    truncated_by_time_limit: bool
    diagnostics: dict[str, object] = field(default_factory=dict)


def raster_line(start: GridPoint, stop: GridPoint) -> list[GridPoint]:
    """Bresenham rasterization including both endpoints."""
    y0, x0 = start
    y1, x1 = stop
    dx = abs(x1 - x0)
    dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    error = dx + dy
    points: list[GridPoint] = []
    while True:
        points.append((y0, x0))
        if x0 == x1 and y0 == y1:
            break
        doubled = 2 * error
        if doubled >= dy:
            error += dy
            x0 += sx
        if doubled <= dx:
            error += dx
            y0 += sy
    return points


class InspectionDemandMap:
    """Accumulate user strokes; repeated/darker strokes request more cleaning."""

    def __init__(
        self,
        allowed_mask: np.ndarray,
        max_depth: float = 4.0,
    ) -> None:
        if max_depth <= 0:
            raise ValueError("max_depth must be positive")
        self.allowed_mask = allowed_mask.astype(bool, copy=True)
        self.max_depth = float(max_depth)
        self.depth = np.zeros(allowed_mask.shape, dtype=np.float32)

    def add_stroke(
        self,
        points: list[GridPoint],
        brush_radius_cells: int = 2,
        depth: float = 1.0,
    ) -> StrokeReceipt:
        """Add one app stroke; overlap within one gesture counts only once."""
        if not points:
            raise ValueError("stroke needs at least one point")
        if depth <= 0:
            raise ValueError("stroke depth must be positive")
        centers = np.zeros(self.depth.shape, dtype=bool)
        for start, stop in zip(points, points[1:]):
            for point in raster_line(start, stop):
                if (0 <= point[0] < centers.shape[0]
                        and 0 <= point[1] < centers.shape[1]):
                    centers[point] = True
        if len(points) == 1:
            point = points[0]
            if (0 <= point[0] < centers.shape[0]
                    and 0 <= point[1] < centers.shape[1]):
                centers[point] = True
        requested = dilate_disk(centers, brush_radius_cells)
        accepted = requested & self.allowed_mask
        rejected = requested & ~self.allowed_mask
        self.depth[accepted] = np.minimum(
            self.max_depth,
            self.depth[accepted] + depth,
        )
        return StrokeReceipt(
            accepted_cells=int(accepted.sum()),
            rejected_cells=int(rejected.sum()),
            requested_depth=float(depth),
            maximum_depth_after=float(self.depth.max(initial=0.0)),
        )

    def clear(self) -> None:
        self.depth.fill(0.0)

    @property
    def marked_mask(self) -> np.ndarray:
        return self.depth > 0.0


class InspectionRecleanPlanner:
    """Turn heatmap depth into extra passes, slower speeds, and bounded time."""

    def __init__(
        self,
        navigation_mask: np.ndarray,
        cleaning_radius_cells: int = 2,
        row_overlap: float = 0.20,
        base_speed_mps: float = 0.12,
        minimum_speed_mps: float = 0.05,
        max_job_seconds: float = 1800.0,
    ) -> None:
        if max_job_seconds <= 0:
            raise ValueError("max_job_seconds must be positive")
        self.navigation_mask = navigation_mask.astype(bool, copy=True)
        self.cleaning_radius_cells = cleaning_radius_cells
        self.row_overlap = row_overlap
        self.base_speed_mps = base_speed_mps
        self.minimum_speed_mps = minimum_speed_mps
        self.max_job_seconds = max_job_seconds

    def plan(
        self,
        demand: InspectionDemandMap,
        start: GridPoint,
        resolution_m: float = 0.05,
    ) -> RecleanPlan:
        if demand.depth.shape != self.navigation_mask.shape:
            raise ValueError("demand map shape does not match navigation map")
        levels = np.ceil(demand.depth).astype(np.int16)
        maximum_level = int(levels.max(initial=0))
        passes: list[RecleanPass] = []
        combined_route: list[GridPoint] = []
        current = start
        total_seconds = 0.0
        truncated = False

        for level in range(1, maximum_level + 1):
            requested = (levels >= level) & self.navigation_mask
            if not requested.any():
                continue
            route, _, _ = boustrophedon_route(
                sweep_mask=requested,
                navigation_mask=self.navigation_mask,
                start=current,
                cleaning_radius_cells=self.cleaning_radius_cells,
                row_overlap=self.row_overlap,
            )
            speed = max(
                self.minimum_speed_mps,
                self.base_speed_mps / (1.0 + 0.25 * (level - 1)),
            )
            seconds = route_length(route, resolution_m) / speed
            if total_seconds + seconds > self.max_job_seconds:
                truncated = True
                break
            passes.append(RecleanPass(level, speed, route, seconds))
            if route:
                if combined_route and route[0] == combined_route[-1]:
                    combined_route.extend(route[1:])
                else:
                    combined_route.extend(route)
                current = route[-1]
            total_seconds += seconds

        return RecleanPlan(
            route=combined_route,
            passes=passes,
            estimated_seconds=total_seconds,
            marked_cells=int(demand.marked_mask.sum()),
            maximum_depth=float(demand.depth.max(initial=0.0)),
            truncated_by_time_limit=truncated,
            diagnostics={
                "requested_levels": maximum_level,
                "planned_levels": len(passes),
                "time_limit_seconds": self.max_job_seconds,
            },
        )
