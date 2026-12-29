"""Unit and scenario tests for traversability analysis and full pipeline (Tasks 2.6-2.9)."""

import numpy as np

from terrain_perception.cloud_utils import scalar_grid_to_cost, transform_points
from terrain_perception.evaluate import evaluate_scenario
from terrain_perception.synthetic_terrain import (
    generate_dev_terrain,
    generate_unseen_terrain,
)
from terrain_perception.traversability import (
    CLASS_NON_TRAVERSABLE,
    CLASS_TRAVERSABLE,
    compute_slope_deg,
)


def test_compute_slope_deg_matches_known_ramp():
    res = 0.2
    xs = np.arange(0, 10) * res
    ys = np.arange(0, 10) * res
    gx, _ = np.meshgrid(xs, ys)
    height = (gx * np.tan(np.deg2rad(20.0))).astype(np.float32)
    valid = np.ones_like(height, dtype=bool)
    slope = compute_slope_deg(height, valid, res)
    np.testing.assert_allclose(slope, 20.0, atol=0.1)


def test_transform_points_90deg_yaw():
    pts = np.array([[1.0, 0.0, 0.0]], dtype=np.float32)
    t = np.array([2.0, 3.0, 0.5], dtype=np.float64)
    # 90 deg rotation around +Z: q = [0, 0, sin(45), cos(45)]
    q = np.array([0.0, 0.0, np.sqrt(0.5), np.sqrt(0.5)], dtype=np.float64)
    out = transform_points(pts, t, q)
    np.testing.assert_allclose(out[0], [2.0, 4.0, 0.5], atol=1e-5)


def test_scalar_grid_to_cost_preserves_unknown():
    grid = np.array([[np.nan, 0.0], [5.0, 10.0]], dtype=np.float32)
    valid = np.isfinite(grid)
    cost = scalar_grid_to_cost(grid, valid, vmin=0.0, vmax=10.0)
    assert cost[0, 0] == -1
    assert cost[0, 1] == 0
    assert cost[1, 0] == 50
    assert cost[1, 1] == 100


def test_dev_scenario_classification_accuracy():
    points, regions = generate_dev_terrain()
    output, _, rows, overall_acc = evaluate_scenario('dev', points, regions)

    # Ensure every labelled region was observed and overall accuracy is strong.
    assert all(n_cells > 0 for _, _, n_cells, _, _, _, _ in rows)
    assert overall_acc >= 90.0

    # Check traversability cost range matches Nav2 OccupancyGrid convention.
    costs = output.features.traversability_cost
    assert int(np.min(costs)) >= -1
    assert int(np.max(costs)) <= 100
    assert np.any(output.features.traversability_class == CLASS_TRAVERSABLE)
    assert np.any(output.features.traversability_class == CLASS_NON_TRAVERSABLE)


def test_unseen_scenario_generalization_accuracy():
    points, regions = generate_unseen_terrain()
    _, _, rows, overall_acc = evaluate_scenario('unseen', points, regions)

    assert all(n_cells > 0 for _, _, n_cells, _, _, _, _ in rows)
    assert overall_acc >= 85.0
