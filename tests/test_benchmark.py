"""Fair-comparison and winner-rule tests."""

from oomwoo_adaptive_clean.benchmark import (
    choose_runtime,
    run_route_ab,
    run_workflow_checks,
)


def test_route_ab_uses_same_target_and_passes_safety_gates():
    metrics, plans = run_route_ab()
    assert len(metrics) == 2 * len(plans)
    assert all(item.safe for item in metrics)
    for pair in plans.values():
        assert pair["baseline"].target_cells == pair["adaptive"].target_cells


def test_winner_rule_keeps_baseline_engine_when_no_ten_percent_gain():
    metrics, _ = run_route_ab()
    decision = choose_runtime(metrics)
    assert decision["adaptive_coverage_non_inferior"]
    assert not decision["replace_baseline_route_engine"]
    assert decision["runtime_name"] == "AdaptiveTeachClean-Hybrid"


def test_dynamic_workflow_revisits_without_changing_denominator():
    checks = run_workflow_checks()
    dynamic = next(
        item for item in checks
        if item["check"] == "temporary obstacle denominator and revisit"
    )
    assert dynamic["denominator_preserved"]
    assert dynamic["passed"]


def test_post_inspection_depth_increases_reclean_time():
    checks = run_workflow_checks()
    inspection = next(
        item for item in checks
        if item["check"] == "post-inspection stroke depth controls reclean time"
    )
    assert inspection["deep_passes"] > inspection["light_passes"]
    assert inspection["deep_seconds"] > inspection["light_seconds"]
    assert inspection["passed"]
