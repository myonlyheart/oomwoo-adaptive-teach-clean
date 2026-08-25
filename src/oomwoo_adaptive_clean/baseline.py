"""Baseline: whole-map reachable-area coverage used by the original planner."""

from __future__ import annotations

from time import perf_counter

import numpy as np

from .coverage import boustrophedon_route
from .grid import dilate_disk, flood_fill, nearest_true
from .models import GridPoint, PlanResult


class BaselineMapPlanner:
    """Plan all reachable free space from the occupancy grid."""

    name = "baseline_map_bcd"

    def __init__(
        self,
        robot_radius_cells: int = 2,
        cleaning_radius_cells: int = 2,
        row_overlap: float = 0.15,
    ) -> None:
        self.robot_radius_cells = robot_radius_cells
        self.cleaning_radius_cells = cleaning_radius_cells
        self.row_overlap = row_overlap

    def navigable_mask(self, raw_free: np.ndarray) -> np.ndarray:
        obstacles = ~raw_free.astype(bool)
        return raw_free.astype(bool) & ~dilate_disk(
            obstacles, self.robot_radius_cells)

    def plan(
        self,
        raw_free: np.ndarray,
        start: GridPoint,
        allowed_mask: np.ndarray | None = None,
    ) -> PlanResult:
        started = perf_counter()
        navigation = self.navigable_mask(raw_free)
        if allowed_mask is not None:
            if allowed_mask.shape != raw_free.shape:
                raise ValueError("allowed_mask shape does not match map")
            navigation &= allowed_mask.astype(bool)
        seed = nearest_true(navigation, start)
        if seed is None:
            empty = np.zeros_like(raw_free, dtype=bool)
            return PlanResult(
                algorithm=self.name,
                route=[],
                navigation_mask=empty,
                target_mask=empty,
                covered_mask=empty,
                planning_ms=(perf_counter() - started) * 1000.0,
                diagnostics={"error": "no reachable free cell"},
            )
        reachable = flood_fill(navigation, seed)
        route, covered, diagnostics = boustrophedon_route(
            sweep_mask=reachable,
            navigation_mask=reachable,
            start=seed,
            cleaning_radius_cells=self.cleaning_radius_cells,
            row_overlap=self.row_overlap,
        )
        return PlanResult(
            algorithm=self.name,
            route=route,
            navigation_mask=reachable,
            target_mask=reachable,
            covered_mask=covered,
            planning_ms=(perf_counter() - started) * 1000.0,
            diagnostics=diagnostics,
        )
