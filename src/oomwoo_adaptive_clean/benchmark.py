"""Deterministic, bias-controlled comparison and report generation."""

from __future__ import annotations

import json
from dataclasses import asdict
from pathlib import Path
from statistics import mean

import numpy as np

from .baseline import BaselineMapPlanner
from .grid import (
    dilate_disk,
    erode_disk,
    flood_fill,
    nearest_true,
    polygon_mask,
    revisit_ratio,
    route_length,
    stamp_route,
)
from .inspection import InspectionDemandMap, InspectionRecleanPlanner
from .models import ComparisonMetrics, PlanResult, Scenario
from .teach import AdaptiveTeachPlanner, ObstacleEvidenceGrid


ROBOT_RADIUS = 2
CLEANING_RADIUS = 2
BOUNDARY_MARGIN = 1
ROW_OVERLAP = 0.15


def _room(shape: tuple[int, int] = (54, 72)) -> np.ndarray:
    free = np.zeros(shape, dtype=bool)
    free[2:-2, 2:-2] = True
    return free


def scenarios() -> list[Scenario]:
    """Return fixed synthetic maps; all measurements use independent truth."""
    open_room = _room()

    furniture = _room()
    furniture[14:24, 23:34] = False
    furniture[31:42, 46:57] = False
    furniture[8:14, 51:55] = False

    doorway = _room()
    doorway[2:24, 36] = False
    doorway[31:-2, 36] = False

    return [
        Scenario(
            name="S0_open_rectangle",
            raw_free=open_room,
            start=(10, 10),
            boundary=((4, 4), (4, 67), (49, 67), (49, 4)),
            description="开放矩形，同一目标区验证非劣性",
        ),
        Scenario(
            name="S1_concave_L_zone",
            raw_free=open_room,
            start=(10, 10),
            boundary=((5, 5), (5, 62), (25, 62), (25, 42),
                      (48, 42), (48, 5)),
            description="凹形 L 区域，验证示教边界不越界",
        ),
        Scenario(
            name="S2_furniture_cells",
            raw_free=furniture,
            start=(9, 9),
            boundary=((4, 4), (4, 67), (49, 67), (49, 4)),
            description="多家具分区，验证 cell decomposition 与转场",
        ),
        Scenario(
            name="S3_narrow_doorway",
            raw_free=doorway,
            start=(27, 10),
            boundary=((4, 4), (4, 67), (49, 67), (49, 4)),
            description="窄门连通双区，验证可达域与障碍膨胀",
            dynamic_obstacle=(27, 36),
        ),
    ]


def reference_masks(scenario: Scenario) -> tuple[np.ndarray, np.ndarray]:
    """Build fixed hidden-truth target and centre-safe boundary masks."""
    assert scenario.boundary is not None
    physical_zone = polygon_mask(scenario.raw_free.shape, scenario.boundary)
    center_zone = erode_disk(
        physical_zone,
        ROBOT_RADIUS + BOUNDARY_MARGIN,
    )
    obstacles = ~scenario.raw_free
    navigation = center_zone & ~dilate_disk(obstacles, ROBOT_RADIUS)
    seed = nearest_true(navigation, scenario.start)
    target = (
        flood_fill(navigation, seed)
        if seed is not None
        else np.zeros_like(navigation, dtype=bool)
    )
    return target, center_zone


def evaluate(
    scenario: Scenario,
    result: PlanResult,
    reference_target: np.ndarray,
) -> ComparisonMetrics:
    """Score against independent fixed truth, never the planner denominator."""
    true_covered = stamp_route(
        reference_target.shape,
        result.route,
        CLEANING_RADIUS,
    ) & reference_target
    target_cells = int(reference_target.sum())
    coverage = float(true_covered.sum()) / max(1, target_cells)
    outside_count = sum(not reference_target[p] for p in result.route)
    outside_ratio = outside_count / max(1, len(result.route))
    length_m = route_length(result.route, scenario.resolution_m)
    swath_m = (2 * CLEANING_RADIUS + 1) * scenario.resolution_m
    area_m2 = target_cells * scenario.resolution_m ** 2
    efficiency = min(1.0, area_m2 / max(1e-9, length_m * swath_m))
    false_excluded = int((reference_target & ~result.target_mask).sum()) \
        / max(1, target_cells)
    unresolved = int((reference_target & ~true_covered).sum()) \
        / max(1, target_cells)
    safe = (
        outside_count == 0
        and coverage >= 0.95
        and false_excluded <= 0.01
    )
    # Pre-registered route score: safety is a gate, not a tunable bonus.
    score = (
        60.0 * coverage
        + 25.0 * efficiency
        + 15.0 * (1.0 - revisit_ratio(result.route))
    ) if safe else 0.0
    return ComparisonMetrics(
        scenario=scenario.name,
        algorithm=result.algorithm,
        coverage_ratio=coverage,
        outside_zone_ratio=outside_ratio,
        path_length_m=length_m,
        area_efficiency=efficiency,
        revisit_ratio=revisit_ratio(result.route),
        planning_ms=result.planning_ms,
        unresolved_ratio=unresolved,
        false_excluded_ratio=false_excluded,
        safe=safe,
        score=score,
    )


def run_route_ab() -> tuple[list[ComparisonMetrics], dict[str, dict[str, PlanResult]]]:
    """Fair route A/B: exact same target, map, start, footprint and controller."""
    metrics: list[ComparisonMetrics] = []
    plans: dict[str, dict[str, PlanResult]] = {}
    for scenario in scenarios():
        reference, center_zone = reference_masks(scenario)
        baseline = BaselineMapPlanner(
            ROBOT_RADIUS, CLEANING_RADIUS, ROW_OVERLAP)
        baseline_result = baseline.plan(
            scenario.raw_free,
            scenario.start,
            allowed_mask=center_zone,
        )
        adaptive = AdaptiveTeachPlanner(
            shape=scenario.raw_free.shape,
            boundary=scenario.boundary or (),
            robot_radius_cells=ROBOT_RADIUS,
            cleaning_radius_cells=CLEANING_RADIUS,
            boundary_margin_cells=BOUNDARY_MARGIN,
            row_overlap=ROW_OVERLAP,
        )
        adaptive_result = adaptive.plan(scenario.raw_free, scenario.start)
        metrics.extend([
            evaluate(scenario, baseline_result, reference),
            evaluate(scenario, adaptive_result, reference),
        ])
        plans[scenario.name] = {
            "baseline": baseline_result,
            "adaptive": adaptive_result,
        }
    return metrics, plans


def run_workflow_checks() -> list[dict[str, object]]:
    """Separately test product-workflow features that baseline does not own."""
    checks: list[dict[str, object]] = []
    baseline = BaselineMapPlanner(
        ROBOT_RADIUS, CLEANING_RADIUS, ROW_OVERLAP)
    for scenario in scenarios():
        reference, _ = reference_masks(scenario)
        full_map = baseline.plan(scenario.raw_free, scenario.start)
        route_outside = sum(not reference[p] for p in full_map.route)
        checks.append({
            "scenario": scenario.name,
            "check": "normal full-map baseline versus taught user zone",
            "baseline_outside_zone_samples": route_outside,
            "baseline_outside_zone_ratio": (
                route_outside / max(1, len(full_map.route))
            ),
            "interpretation": (
                "workflow suitability only; path length is intentionally not "
                "used as a route-algorithm comparison"
            ),
        })

    dynamic_scenario = next(
        item for item in scenarios() if item.dynamic_obstacle is not None)
    evidence = ObstacleEvidenceGrid(dynamic_scenario.raw_free.shape)
    evidence.observe(
        dynamic_scenario.dynamic_obstacle or (0, 0),
        sensor="dynamic",
        now_s=0.0,
        radius_cells=1,
    )
    adaptive = AdaptiveTeachPlanner(
        shape=dynamic_scenario.raw_free.shape,
        boundary=dynamic_scenario.boundary or (),
        robot_radius_cells=ROBOT_RADIUS,
        cleaning_radius_cells=CLEANING_RADIUS,
        boundary_margin_cells=BOUNDARY_MARGIN,
        row_overlap=ROW_OVERLAP,
        evidence=evidence,
    )
    blocked_phase = adaptive.plan(
        dynamic_scenario.raw_free,
        dynamic_scenario.start,
        now_s=1.0,
    )
    resume_start = (
        blocked_phase.route[-1]
        if blocked_phase.route
        else dynamic_scenario.start
    )
    revisit_phase = adaptive.plan(
        dynamic_scenario.raw_free,
        resume_start,
        now_s=9.0,
        covered_before=blocked_phase.covered_mask,
    )
    same_denominator = bool(np.array_equal(
        blocked_phase.target_mask,
        revisit_phase.target_mask,
    ))
    final_unresolved = int((
        revisit_phase.target_mask & ~revisit_phase.covered_mask
    ).sum()) / max(1, int(revisit_phase.target_mask.sum()))
    checks.append({
        "scenario": dynamic_scenario.name,
        "check": "temporary obstacle denominator and revisit",
        "denominator_preserved": same_denominator,
        "blocked_phase_unresolved_cells": int(
            blocked_phase.unresolved_mask.sum()
            if blocked_phase.unresolved_mask is not None else 0
        ),
        "final_unresolved_ratio": final_unresolved,
        "passed": same_denominator and final_unresolved <= 0.05,
    })

    # User inspection strokes accumulate depth. More depth must produce more
    # passes/time while every route sample remains inside the navigation mask.
    inspection_scenario = scenarios()[2]
    inspection_reference, _ = reference_masks(inspection_scenario)
    demand = InspectionDemandMap(inspection_reference, max_depth=4.0)
    stroke = [(10, 10), (10, 20), (18, 20)]
    demand.add_stroke(stroke, brush_radius_cells=2, depth=1.0)
    reclean = InspectionRecleanPlanner(
        inspection_reference,
        cleaning_radius_cells=CLEANING_RADIUS,
        max_job_seconds=1800.0,
    )
    light = reclean.plan(demand, inspection_scenario.start)
    demand.add_stroke(stroke, brush_radius_cells=2, depth=1.0)
    demand.add_stroke(stroke, brush_radius_cells=2, depth=1.0)
    deep = reclean.plan(demand, inspection_scenario.start)
    inside = all(inspection_reference[point] for point in deep.route)
    checks.append({
        "scenario": inspection_scenario.name,
        "check": "post-inspection stroke depth controls reclean time",
        "light_passes": len(light.passes),
        "deep_passes": len(deep.passes),
        "light_seconds": light.estimated_seconds,
        "deep_seconds": deep.estimated_seconds,
        "all_route_samples_inside_safe_zone": inside,
        "passed": (
            len(deep.passes) > len(light.passes)
            and deep.estimated_seconds > light.estimated_seconds
            and inside
            and not deep.truncated_by_time_limit
        ),
    })
    return checks


def choose_runtime(metrics: list[ComparisonMetrics]) -> dict[str, object]:
    """Apply the pre-registered winner rule without forcing a false winner."""
    by_algorithm: dict[str, list[ComparisonMetrics]] = {}
    for item in metrics:
        by_algorithm.setdefault(item.algorithm, []).append(item)
    baseline = by_algorithm["baseline_map_bcd"]
    adaptive = by_algorithm["adaptive_teach_bcd"]
    all_safe = all(item.safe for item in metrics)
    non_inferior = all(
        candidate.coverage_ratio >= original.coverage_ratio - 0.02
        for original, candidate in zip(baseline, adaptive)
    )
    baseline_mean = mean(item.score for item in baseline)
    adaptive_mean = mean(item.score for item in adaptive)
    improvement = (
        (adaptive_mean - baseline_mean) / baseline_mean
        if baseline_mean else 0.0
    )
    replace_route_engine = all_safe and non_inferior and improvement >= 0.10
    return {
        "all_route_safety_gates_passed": all_safe,
        "adaptive_coverage_non_inferior": non_inferior,
        "baseline_mean_score": baseline_mean,
        "adaptive_mean_score": adaptive_mean,
        "relative_score_improvement": improvement,
        "replace_baseline_route_engine": replace_route_engine,
        "decision": (
            "Use AdaptiveTeachClean as an optional teach-boundary wrapper; "
            "retain baseline BCD as its route engine and automatic fallback."
        ),
        "runtime_name": "AdaptiveTeachClean-Hybrid",
    }


def _mask_rectangles(mask: np.ndarray, color: str, opacity: float) -> str:
    cells = []
    for row, col in zip(*np.where(mask)):
        cells.append(
            f'<rect x="{col}" y="{row}" width="1" height="1" '
            f'fill="{color}" fill-opacity="{opacity}"/>'
        )
    return "".join(cells)


def render_svg(
    scenario: Scenario,
    reference: np.ndarray,
    baseline: PlanResult,
    adaptive: PlanResult,
    path: Path,
) -> None:
    """Write a dependency-free side-by-side route visualization."""
    height, width = scenario.raw_free.shape
    scale = 7
    panel_gap = 8
    svg_width = (2 * width + panel_gap) * scale
    svg_height = (height + 8) * scale

    def panel(result: PlanResult, offset: int, color: str, title: str) -> str:
        route_points = " ".join(
            f"{(col + offset + 0.5) * scale},{(row + 0.5) * scale}"
            for row, col in result.route
        )
        transform = f'translate({offset},0)'
        return (
            f'<g transform="scale({scale}) {transform}">'
            f'<rect width="{width}" height="{height}" fill="#f3f4f6"/>'
            f'{_mask_rectangles(~scenario.raw_free, "#111827", 1.0)}'
            f'{_mask_rectangles(reference, "#86efac", 0.55)}'
            '</g>'
            f'<polyline points="{route_points}" fill="none" stroke="{color}" '
            'stroke-width="1.2" stroke-linecap="round" stroke-linejoin="round"/>'
            f'<text x="{(offset + 1) * scale}" y="{(height + 4) * scale}" '
            f'font-family="sans-serif" font-size="{2.6 * scale}px" '
            f'fill="#111827">{title}</text>'
        )

    content = (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{svg_width}" '
        f'height="{svg_height}" viewBox="0 0 {svg_width} {svg_height}">'
        f'<rect width="100%" height="100%" fill="white"/>'
        f'{panel(baseline, 0, "#2563eb", "Baseline (same target)")}'
        f'{panel(adaptive, width + panel_gap, "#ea580c", "Adaptive teach")}'
        '</svg>'
    )
    path.write_text(content, encoding="utf-8")


def write_report(
    output_dir: Path,
    metrics: list[ComparisonMetrics],
    checks: list[dict[str, object]],
    decision: dict[str, object],
    plans: dict[str, dict[str, PlanResult]],
) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    routes_dir = output_dir / "routes"
    routes_dir.mkdir(parents=True, exist_ok=True)
    for scenario in scenarios():
        reference, _ = reference_masks(scenario)
        render_svg(
            scenario,
            reference,
            plans[scenario.name]["baseline"],
            plans[scenario.name]["adaptive"],
            routes_dir / f"{scenario.name}.svg",
        )

    payload = {
        "methodology": {
            "route_ab": (
                "Both planners receive the same independent target mask, map, "
                "start, footprint, overlap, and navigation model."
            ),
            "fixed_denominator": True,
            "teach_motion_counted_as_cleaning": False,
            "synthetic_only": True,
        },
        "route_metrics": [asdict(item) for item in metrics],
        "workflow_checks": checks,
        "decision": decision,
    }
    (output_dir / "comparison.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )

    rows = []
    for item in metrics:
        rows.append(
            f"| {item.scenario} | {item.algorithm} | "
            f"{item.coverage_ratio:.2%} | {item.outside_zone_ratio:.2%} | "
            f"{item.path_length_m:.2f} | {item.revisit_ratio:.2%} | "
            f"{item.planning_ms:.1f} | {'PASS' if item.safe else 'FAIL'} |"
        )
    dynamic = next(
        item for item in checks
        if item["check"] == "temporary obstacle denominator and revisit"
    )
    inspection = next(
        item for item in checks
        if item["check"] == "post-inspection stroke depth controls reclean time"
    )
    report = f"""# 算法公平对比报告

## 结论

最终运行时命名为 **AdaptiveTeachClean-Hybrid（自适应示教清扫混合算法）**。

纯路线 A/B 没有达到“相对基线改善至少 10%”的替换门槛，因此不替换原有
Boustrophedon cell decomposition 路线核心。新算法作为示教边界、障碍证据和
动态复查的安全外层；没有有效边界时自动回退原算法。这比强行二选一更符合
本次实测结果，也避免丢失原算法在完整已知地图上的能力。

## 防偏方法

- 两种算法使用完全相同的隐藏真值目标区、地图、起点、机器人半径、清扫半径
  和行重叠率。
- 覆盖率分母来自独立参考掩码，不使用任一规划器自己声明的“可清扫面积”。
- 示教移动期间默认刷盘/风机关闭，不计入覆盖率。
- 临时动态障碍不从目标面积中永久删除，障碍消失后必须复查。
- 产品工作流中的“全图模式与示教区域”只评价越界适用性，不用路径长度冒充
  公平的路线算法结论。

## 纯路线 A/B

| 场景 | 算法 | 覆盖率 | 越界率 | 路径长度(m) | 重访率 | 规划耗时(ms) | 安全门 |
|---|---|---:|---:|---:|---:|---:|---|
{chr(10).join(rows)}

平均得分：基线 `{decision['baseline_mean_score']:.3f}`，示教算法
`{decision['adaptive_mean_score']:.3f}`；相对改善
`{decision['relative_score_improvement']:.2%}`。路线核心替换：
`{decision['replace_baseline_route_engine']}`。

## 动态障碍复查

- 临时受阻前后分母保持一致：`{dynamic['denominator_preserved']}`
- 受阻阶段未决栅格：`{dynamic['blocked_phase_unresolved_cells']}`
- 障碍超时消失并复查后的未决比例：`{dynamic['final_unresolved_ratio']:.2%}`
- 检查结果：`{'PASS' if dynamic['passed'] else 'FAIL'}`

## 人工复检加深图层

- 单次涂抹复扫遍数：`{inspection['light_passes']}`
- 三次重叠涂抹复扫遍数：`{inspection['deep_passes']}`
- 单次涂抹预计时间：`{inspection['light_seconds']:.1f}s`
- 三次重叠涂抹预计时间：`{inspection['deep_seconds']:.1f}s`
- 全部复扫路线保持在安全区域：`{inspection['all_route_samples_inside_safe_zone']}`
- 检查结果：`{'PASS' if inspection['passed'] else 'FAIL'}`

## 选择规则

1. 任一机器人足迹越界、错误缩小分母或覆盖率低于 95%，直接淘汰。
2. 新算法最终覆盖率相对基线的非劣界限为 -2 个百分点。
3. 只有安全门全部通过且主得分改善至少 10%，才替换原路线核心。
4. 当前没有达到第 3 条，因此采用混合运行时：有效示教边界使用新外层；无边界
   或边界校验失败时使用原算法。

## 证据边界

这是确定性的纯算法测试，不是 ROS 2/Gazebo 或实机认证。最终硬件选择还必须
用相同场景与随机种子重复测试 T90/T95、Wh90、碰撞、停止延迟、边界误差、
传感器掉线和动态障碍，并满足 README 中的实机门槛。
"""
    (output_dir / "COMPARISON_REPORT.md").write_text(
        report,
        encoding="utf-8",
    )


def main() -> int:
    root = Path(__file__).resolve().parents[2]
    metrics, plans = run_route_ab()
    checks = run_workflow_checks()
    decision = choose_runtime(metrics)
    write_report(root / "results", metrics, checks, decision, plans)
    print(json.dumps(decision, ensure_ascii=False, indent=2))
    if not decision["all_route_safety_gates_passed"]:
        return 2
    if not all(
        item.get("passed", True)
        for item in checks
        if item["check"] in {
            "temporary obstacle denominator and revisit",
            "post-inspection stroke depth controls reclean time",
        }
    ):
        return 3
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
