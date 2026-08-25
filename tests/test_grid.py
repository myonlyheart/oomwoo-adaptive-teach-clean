"""Geometry and graph regression tests."""

import numpy as np

from oomwoo_adaptive_clean.grid import (
    dilate_disk,
    erode_disk,
    polygon_mask,
    validate_polygon,
)


def test_disk_dilation_preserves_diagonal_clearance():
    mask = np.zeros((11, 11), dtype=bool)
    mask[5, 5] = True
    out = dilate_disk(mask, 3)
    assert out[7, 7]
    assert not out[8, 8]


def test_erosion_treats_outside_grid_as_blocked():
    mask = np.ones((9, 9), dtype=bool)
    out = erode_disk(mask, 2)
    assert not out[0, 0]
    assert out[4, 4]


def test_polygon_validation_rejects_bow_tie():
    valid, reason = validate_polygon(
        ((2, 2), (12, 12), (2, 12), (12, 2)),
        (20, 20),
    )
    assert not valid
    assert "intersect" in reason


def test_polygon_mask_handles_concave_zone():
    vertices = ((2, 2), (2, 14), (7, 14), (7, 8), (14, 8), (14, 2))
    mask = polygon_mask((18, 18), vertices)
    assert mask[4, 4]
    assert mask[10, 4]
    assert not mask[10, 12]

