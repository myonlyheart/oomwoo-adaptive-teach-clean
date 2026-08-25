"""Safe mode selection: teach mode when valid, baseline otherwise."""

from __future__ import annotations

import numpy as np

from .baseline import BaselineMapPlanner
from .models import GridPoint, PlanResult
from .teach import AdaptiveTeachPlanner, BoundaryError


class HybridCoveragePlanner:
    """Expose one interface while retaining the proven baseline fallback."""

    def __init__(
        self,
        robot_radius_cells: int = 2,
        cleaning_radius_cells: int = 2,
        boundary_margin_cells: int = 1,
        row_overlap: float = 0.15,
    ) -> None:
        self.robot_radius_cells = robot_radius_cells
        self.cleaning_radius_cells = cleaning_radius_cells
        self.boundary_margin_cells = boundary_margin_cells
        self.row_overlap = row_overlap

    def plan(
        self,
        raw_free: np.ndarray,
        start: GridPoint,
        boundary: tuple[GridPoint, ...] | None = None,
    ) -> PlanResult:
        if boundary is not None:
            try:
                planner = AdaptiveTeachPlanner(
                    shape=raw_free.shape,
                    boundary=boundary,
                    robot_radius_cells=self.robot_radius_cells,
                    cleaning_radius_cells=self.cleaning_radius_cells,
                    boundary_margin_cells=self.boundary_margin_cells,
                    row_overlap=self.row_overlap,
                )
                result = planner.plan(raw_free, start)
                result.diagnostics["selected_mode"] = "teach_boundary"
                return result
            except BoundaryError as error:
                fallback_reason = str(error)
        else:
            fallback_reason = "no taught boundary"

        baseline = BaselineMapPlanner(
            robot_radius_cells=self.robot_radius_cells,
            cleaning_radius_cells=self.cleaning_radius_cells,
            row_overlap=self.row_overlap,
        )
        result = baseline.plan(raw_free, start)
        result.diagnostics.update({
            "selected_mode": "baseline_fallback",
            "fallback_reason": fallback_reason,
        })
        return result
