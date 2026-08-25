"""Post-clean inspection heatmap tests."""

import numpy as np

from oomwoo_adaptive_clean.inspection import (
    InspectionDemandMap,
    InspectionRecleanPlanner,
)


def allowed_area() -> np.ndarray:
    mask = np.zeros((30, 40), dtype=bool)
    mask[3:27, 3:37] = True
    mask[12:18, 18:23] = False
    return mask


def test_repeated_strokes_accumulate_but_are_capped():
    demand = InspectionDemandMap(allowed_area(), max_depth=3.0)
    stroke = [(6, 6), (6, 14)]
    for _ in range(5):
        demand.add_stroke(stroke, brush_radius_cells=1)
    assert demand.depth[6, 10] == 3.0
    assert demand.depth.max() == 3.0


def test_stroke_outside_navigation_is_rejected():
    demand = InspectionDemandMap(allowed_area())
    receipt = demand.add_stroke([(0, 0), (0, 8)], brush_radius_cells=1)
    assert receipt.accepted_cells == 0
    assert receipt.rejected_cells > 0
    assert not demand.marked_mask.any()


def test_deeper_paint_creates_more_passes_and_time():
    navigation = allowed_area()
    demand = InspectionDemandMap(navigation)
    stroke = [(7, 7), (7, 15), (10, 15)]
    demand.add_stroke(stroke)
    planner = InspectionRecleanPlanner(navigation, max_job_seconds=1800.0)
    light = planner.plan(demand, (5, 5))
    demand.add_stroke(stroke)
    demand.add_stroke(stroke)
    deep = planner.plan(demand, (5, 5))
    assert len(deep.passes) == 3
    assert len(deep.passes) > len(light.passes)
    assert deep.estimated_seconds > light.estimated_seconds
    assert all(navigation[point] for point in deep.route)


def test_reclean_job_obeys_time_limit():
    navigation = allowed_area()
    demand = InspectionDemandMap(navigation, max_depth=4.0)
    for _ in range(4):
        demand.add_stroke([(5, 5), (24, 35)], brush_radius_cells=3)
    planner = InspectionRecleanPlanner(navigation, max_job_seconds=1.0)
    result = planner.plan(demand, (5, 5))
    assert result.truncated_by_time_limit
    assert result.estimated_seconds <= 1.0

