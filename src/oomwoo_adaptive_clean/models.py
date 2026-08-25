"""Shared data models for the planners and benchmark."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np

GridPoint = tuple[int, int]


@dataclass
class PlanResult:
    """A complete planner result in grid coordinates."""

    algorithm: str
    route: list[GridPoint]
    navigation_mask: np.ndarray
    target_mask: np.ndarray
    covered_mask: np.ndarray
    planning_ms: float
    unresolved_mask: np.ndarray | None = None
    diagnostics: dict[str, Any] = field(default_factory=dict)

    @property
    def target_cells(self) -> int:
        return int(self.target_mask.sum())

    @property
    def covered_cells(self) -> int:
        return int((self.covered_mask & self.target_mask).sum())

    @property
    def coverage_ratio(self) -> float:
        if self.target_cells == 0:
            return 0.0
        return self.covered_cells / self.target_cells


@dataclass(frozen=True)
class Scenario:
    """Deterministic benchmark scenario."""

    name: str
    raw_free: np.ndarray
    start: GridPoint
    boundary: tuple[GridPoint, ...] | None
    description: str
    resolution_m: float = 0.05
    dynamic_obstacle: GridPoint | None = None


@dataclass(frozen=True)
class ComparisonMetrics:
    """Comparable metrics for one algorithm in one scenario."""

    scenario: str
    algorithm: str
    coverage_ratio: float
    outside_zone_ratio: float
    path_length_m: float
    area_efficiency: float
    revisit_ratio: float
    planning_ms: float
    unresolved_ratio: float
    false_excluded_ratio: float
    safe: bool
    score: float
