"""Teach-boundary planning, obstacle evidence, and remaining-area replanning."""

from __future__ import annotations

from dataclasses import dataclass
from time import perf_counter

import numpy as np

from .coverage import boustrophedon_route
from .grid import (
    dilate_disk,
    erode_disk,
    flood_fill,
    nearest_true,
    polygon_mask,
    validate_polygon,
)
from .models import GridPoint, PlanResult


class BoundaryError(ValueError):
    """Raised when a taught boundary is unsafe or geometrically invalid."""


@dataclass(frozen=True)
class EvidenceConfig:
    """Sensor confidence and dynamic-obstacle lifetime."""

    confirmation_threshold: float = 3.0
    lidar_weight: float = 1.5
    tof_weight: float = 2.0
    bumper_weight: float = 4.0
    cliff_weight: float = 1000.0
    dynamic_ttl_s: float = 8.0


class ObstacleEvidenceGrid:
    """Fuse repeated sensor observations without making people permanent walls."""

    STATIC_SENSORS = {"lidar", "tof", "bumper", "cliff"}

    def __init__(
        self,
        shape: tuple[int, int],
        config: EvidenceConfig | None = None,
    ) -> None:
        self.config = config or EvidenceConfig()
        self.static_score = np.zeros(shape, dtype=np.float32)
        self.dynamic_expiry = np.zeros(shape, dtype=np.float64)

    def _observation_mask(self, center: GridPoint, radius: int) -> np.ndarray:
        mask = np.zeros(self.static_score.shape, dtype=bool)
        if (0 <= center[0] < mask.shape[0]
                and 0 <= center[1] < mask.shape[1]):
            mask[center] = True
        return dilate_disk(mask, radius)

    def observe(
        self,
        center: GridPoint,
        sensor: str,
        now_s: float,
        radius_cells: int = 0,
    ) -> None:
        """Add static evidence or a temporary dynamic-obstacle observation."""
        cells = self._observation_mask(center, radius_cells)
        if sensor == "dynamic":
            self.dynamic_expiry[cells] = np.maximum(
                self.dynamic_expiry[cells],
                now_s + self.config.dynamic_ttl_s,
            )
            return
        if sensor not in self.STATIC_SENSORS:
            raise ValueError(f"unsupported sensor: {sensor}")
        weight = {
            "lidar": self.config.lidar_weight,
            "tof": self.config.tof_weight,
            "bumper": self.config.bumper_weight,
            "cliff": self.config.cliff_weight,
        }[sensor]
        self.static_score[cells] += weight

    def confirmed_static(self) -> np.ndarray:
        return self.static_score >= self.config.confirmation_threshold

    def active_dynamic(self, now_s: float) -> np.ndarray:
        return self.dynamic_expiry > now_s


class AdaptiveTeachPlanner:
    """Restrict coverage to a validated taught polygon and replan evidence."""

    name = "adaptive_teach_bcd"

    def __init__(
        self,
        shape: tuple[int, int],
        boundary: tuple[GridPoint, ...],
        robot_radius_cells: int = 2,
        cleaning_radius_cells: int = 2,
        boundary_margin_cells: int = 1,
        row_overlap: float = 0.15,
        evidence: ObstacleEvidenceGrid | None = None,
    ) -> None:
        valid, reason = validate_polygon(boundary, shape)
        if not valid:
            raise BoundaryError(reason)
        self.shape = shape
        self.boundary = boundary
        self.robot_radius_cells = robot_radius_cells
        self.cleaning_radius_cells = cleaning_radius_cells
        self.boundary_margin_cells = boundary_margin_cells
        self.row_overlap = row_overlap
        self.evidence = evidence or ObstacleEvidenceGrid(shape)
        physical_zone = polygon_mask(shape, boundary)
        self.center_zone = erode_disk(
            physical_zone,
            robot_radius_cells + boundary_margin_cells,
        )
        if not self.center_zone.any():
            raise BoundaryError("boundary disappears after footprint clearance")

    def _static_navigation(
        self,
        raw_free: np.ndarray,
    ) -> np.ndarray:
        obstacles = ~raw_free.astype(bool) | self.evidence.confirmed_static()
        return self.center_zone & ~dilate_disk(
            obstacles, self.robot_radius_cells)

    def plan(
        self,
        raw_free: np.ndarray,
        start: GridPoint,
        now_s: float = 0.0,
        covered_before: np.ndarray | None = None,
    ) -> PlanResult:
        """Plan remaining static-reachable area around current dynamic obstacles."""
        started = perf_counter()
        prior = (
            np.zeros(self.shape, dtype=bool)
            if covered_before is None
            else covered_before.astype(bool, copy=True)
        )
        static_navigation = self._static_navigation(raw_free)
        static_seed = nearest_true(static_navigation, start)
        if static_seed is None:
            empty = np.zeros(self.shape, dtype=bool)
            return PlanResult(
                algorithm=self.name,
                route=[],
                navigation_mask=empty,
                target_mask=empty,
                covered_mask=prior,
                planning_ms=(perf_counter() - started) * 1000.0,
                diagnostics={"error": "no static-reachable cell inside boundary"},
            )

        # Dynamic obstacles affect this run, but never shrink the denominator.
        static_reachable = flood_fill(static_navigation, static_seed)
        dynamic = dilate_disk(
            self.evidence.active_dynamic(now_s),
            self.robot_radius_cells,
        )
        current_navigation = static_reachable & ~dynamic
        current_seed = nearest_true(current_navigation, start)
        current_reachable = (
            flood_fill(current_navigation, current_seed)
            if current_seed is not None
            else np.zeros(self.shape, dtype=bool)
        )

        pending = static_reachable & ~prior
        sweep_now = pending & current_reachable
        route, newly_covered, diagnostics = boustrophedon_route(
            sweep_mask=sweep_now,
            navigation_mask=current_reachable,
            start=current_seed or static_seed,
            cleaning_radius_cells=self.cleaning_radius_cells,
            row_overlap=self.row_overlap,
        )
        combined_covered = prior | newly_covered
        unresolved = static_reachable & ~combined_covered
        diagnostics.update({
            "static_target_cells": int(static_reachable.sum()),
            "dynamic_blocked_target_cells": int(
                (static_reachable & dynamic).sum()),
            "unresolved_cells": int(unresolved.sum()),
            "boundary_vertices": len(self.boundary),
        })
        return PlanResult(
            algorithm=self.name,
            route=route,
            navigation_mask=current_reachable,
            target_mask=static_reachable,
            covered_mask=combined_covered,
            unresolved_mask=unresolved,
            planning_ms=(perf_counter() - started) * 1000.0,
            diagnostics=diagnostics,
        )

