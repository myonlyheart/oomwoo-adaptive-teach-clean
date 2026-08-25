"""Planner, evidence, and fallback tests."""

import numpy as np

from oomwoo_adaptive_clean.benchmark import reference_masks, scenarios
from oomwoo_adaptive_clean.selector import HybridCoveragePlanner
from oomwoo_adaptive_clean.teach import AdaptiveTeachPlanner, ObstacleEvidenceGrid


def test_evidence_requires_confirmation_but_bumper_is_immediate():
    evidence = ObstacleEvidenceGrid((20, 20))
    evidence.observe((5, 5), "lidar", now_s=0.0)
    assert not evidence.confirmed_static()[5, 5]
    evidence.observe((5, 5), "lidar", now_s=1.0)
    assert evidence.confirmed_static()[5, 5]
    evidence.observe((10, 10), "bumper", now_s=1.0)
    assert evidence.confirmed_static()[10, 10]


def test_dynamic_evidence_expires_without_becoming_static():
    evidence = ObstacleEvidenceGrid((20, 20))
    evidence.observe((6, 6), "dynamic", now_s=2.0, radius_cells=1)
    assert evidence.active_dynamic(3.0)[6, 6]
    assert not evidence.active_dynamic(11.0)[6, 6]
    assert not evidence.confirmed_static()[6, 6]


def test_adaptive_route_stays_in_independent_reference_zone():
    scenario = scenarios()[1]
    reference, _ = reference_masks(scenario)
    planner = AdaptiveTeachPlanner(
        scenario.raw_free.shape,
        scenario.boundary or (),
    )
    result = planner.plan(scenario.raw_free, scenario.start)
    assert result.route
    assert all(reference[point] for point in result.route)
    assert result.coverage_ratio >= 0.95


def test_hybrid_falls_back_when_boundary_is_invalid():
    scenario = scenarios()[0]
    hybrid = HybridCoveragePlanner()
    result = hybrid.plan(
        scenario.raw_free,
        scenario.start,
        boundary=((3, 3), (15, 15), (3, 15), (15, 3)),
    )
    assert result.algorithm == "baseline_map_bcd"
    assert result.diagnostics["selected_mode"] == "baseline_fallback"


def test_temporary_obstacle_does_not_shrink_denominator():
    scenario = scenarios()[-1]
    evidence = ObstacleEvidenceGrid(scenario.raw_free.shape)
    evidence.observe(scenario.dynamic_obstacle or (0, 0), "dynamic", 0.0, 1)
    planner = AdaptiveTeachPlanner(
        scenario.raw_free.shape,
        scenario.boundary or (),
        evidence=evidence,
    )
    blocked = planner.plan(scenario.raw_free, scenario.start, now_s=1.0)
    resumed = planner.plan(
        scenario.raw_free,
        blocked.route[-1],
        now_s=9.0,
        covered_before=blocked.covered_mask,
    )
    assert np.array_equal(blocked.target_mask, resumed.target_mask)
    assert resumed.coverage_ratio >= 0.95

