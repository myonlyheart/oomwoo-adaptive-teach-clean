"""Boustrophedon cellular decomposition shared by both algorithms."""

from __future__ import annotations

import numpy as np

from .grid import grid_distances, nearest_true, shortest_path, stamp_route
from .models import GridPoint


Cell = list[tuple[int, int, int]]


def _contiguous_runs(indices: np.ndarray) -> list[np.ndarray]:
    if indices.size == 0:
        return []
    breaks = np.where(np.diff(indices) > 1)[0] + 1
    return list(np.split(indices, breaks))


def decompose_cells(reachable: np.ndarray) -> list[Cell]:
    """Decompose a mask into cells with one interval per source row."""
    done: list[Cell] = []
    active: list[dict[str, object]] = []
    for row_index in range(reachable.shape[0]):
        columns = np.where(reachable[row_index])[0]
        runs = [
            (int(run[0]), int(run[-1]))
            for run in _contiguous_runs(columns)
        ]
        previous_spans = [cell["span"] for cell in active]
        run_hits: list[list[int]] = [[] for _ in runs]
        cell_hits: list[list[int]] = [[] for _ in active]
        for run_index, (run_a, run_b) in enumerate(runs):
            for cell_index, span in enumerate(previous_spans):
                span_a, span_b = span  # type: ignore[misc]
                if not (run_b < span_a or run_a > span_b):
                    run_hits[run_index].append(cell_index)
                    cell_hits[cell_index].append(run_index)

        next_active: list[dict[str, object]] = []
        consumed: set[int] = set()
        for cell_index, cell in enumerate(active):
            hits = cell_hits[cell_index]
            if len(hits) == 1 and len(run_hits[hits[0]]) == 1:
                run_index = hits[0]
                run_a, run_b = runs[run_index]
                rows = cell["rows"]
                assert isinstance(rows, list)
                rows.append((row_index, run_a, run_b))
                cell["span"] = (run_a, run_b)
                next_active.append(cell)
                consumed.add(run_index)
            else:
                rows = cell["rows"]
                assert isinstance(rows, list)
                done.append(rows)

        for run_index, (run_a, run_b) in enumerate(runs):
            if run_index not in consumed:
                next_active.append({
                    "rows": [(row_index, run_a, run_b)],
                    "span": (run_a, run_b),
                })
        active = next_active

    for cell in active:
        rows = cell["rows"]
        assert isinstance(rows, list)
        done.append(rows)
    return [cell for cell in done if cell]


def _cell_local_mask(cell: Cell) -> tuple[int, int, np.ndarray]:
    row_zero = cell[0][0]
    col_zero = min(a for _, a, _ in cell)
    col_last = max(b for _, _, b in cell)
    mask = np.zeros(
        (cell[-1][0] - row_zero + 1, col_last - col_zero + 1),
        dtype=bool,
    )
    for row, start, stop in cell:
        mask[row - row_zero, start - col_zero:stop - col_zero + 1] = True
    return row_zero, col_zero, mask


def _sample_axis(length: int, step: int, reverse: bool) -> list[int]:
    values = list(range(0, length, step))
    if not values or values[-1] != length - 1:
        values.append(length - 1)
    if reverse:
        values.reverse()
    return values


def _cell_sweep_variants(cell: Cell, row_step: int) -> list[list[GridPoint]]:
    """Return four entry-direction variants along the cell's long axis."""
    row_zero, col_zero, mask = _cell_local_mask(cell)
    height, width = mask.shape
    vertical = height > width
    major_length = width if vertical else height
    variants: list[list[GridPoint]] = []

    for major_reverse in (False, True):
        for minor_reverse in (False, True):
            points: list[GridPoint] = []
            flip = minor_reverse
            for major in _sample_axis(major_length, row_step, major_reverse):
                minor_indices = np.where(
                    mask[:, major] if vertical else mask[major, :]
                )[0]
                for run in _contiguous_runs(minor_indices):
                    values = list(range(int(run[0]), int(run[-1]) + 1))
                    if flip:
                        values.reverse()
                    for minor in values:
                        if vertical:
                            points.append((row_zero + minor, col_zero + major))
                        else:
                            points.append((row_zero + major, col_zero + minor))
                    flip = not flip
            if points:
                variants.append(points)
    return variants


def _append_connected(
    route: list[GridPoint],
    targets: list[GridPoint],
    navigation_mask: np.ndarray,
) -> None:
    """Append targets while explicitly routing every transit through free cells."""
    for target in targets:
        if not route:
            route.append(target)
            continue
        if target == route[-1]:
            continue
        if abs(target[0] - route[-1][0]) + abs(target[1] - route[-1][1]) == 1:
            route.append(target)
            continue
        segment = shortest_path(navigation_mask, route[-1], target)
        if segment:
            route.extend(segment[1:])


def boustrophedon_route(
    sweep_mask: np.ndarray,
    navigation_mask: np.ndarray,
    start: GridPoint,
    cleaning_radius_cells: int,
    row_overlap: float = 0.15,
) -> tuple[list[GridPoint], np.ndarray, dict[str, int]]:
    """Plan coverage of sweep_mask while allowing transit on navigation_mask."""
    if sweep_mask.shape != navigation_mask.shape:
        raise ValueError("sweep and navigation masks must have the same shape")
    if not 0.0 <= row_overlap < 1.0:
        raise ValueError("row_overlap must be in [0, 1)")

    nav_start = nearest_true(navigation_mask, start)
    if nav_start is None:
        empty = np.zeros_like(sweep_mask, dtype=bool)
        return [], empty, {"cells": 0, "unreachable_targets": int(sweep_mask.sum())}

    sweep = sweep_mask & navigation_mask
    cells = decompose_cells(sweep)
    swath = max(1, 2 * cleaning_radius_cells + 1)
    row_step = max(1, int(round(swath * (1.0 - row_overlap))))
    candidates = [
        _cell_sweep_variants(cell, row_step)
        for cell in cells
    ]

    route: list[GridPoint] = [nav_start]
    remaining = list(candidates)
    while remaining:
        distances = grid_distances(navigation_mask, route[-1])
        best: tuple[float, int, list[GridPoint]] | None = None
        for cell_index, variants in enumerate(remaining):
            for variant in variants:
                distance = int(distances[variant[0]])
                if distance < 0:
                    continue
                score = float(distance)
                if best is None or score < best[0]:
                    best = score, cell_index, variant
        if best is None:
            break
        _, cell_index, selected = best
        remaining.pop(cell_index)
        _append_connected(route, selected, navigation_mask)

    covered = stamp_route(sweep.shape, route, cleaning_radius_cells) & sweep
    return route, covered, {
        "cells": len(cells),
        "unreachable_targets": int((sweep & ~covered).sum()),
        "row_step_cells": row_step,
    }
