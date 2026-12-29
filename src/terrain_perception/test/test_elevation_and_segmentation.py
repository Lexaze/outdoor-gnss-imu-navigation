"""Unit tests for ground segmentation and 2D elevation mapping (Tasks 2.4, 2.5)."""

import numpy as np

from terrain_perception.elevation_map import ElevationMap, ElevationMapConfig
from terrain_perception.ground_segmentation import GroundSegConfig, segment_ground


def test_ground_segmentation_separates_box_obstacle():
    rng = np.random.default_rng(7)
    gx, gy = np.meshgrid(np.linspace(0.0, 2.0, 25), np.linspace(0.0, 2.0, 25))
    ground = np.column_stack((gx.ravel(), gy.ravel(), rng.normal(0.0, 0.01, gx.size)))

    # Box obstacle standing 0.8 m above ground at (1.0, 1.0)
    ox = rng.uniform(0.85, 1.15, 60)
    oy = rng.uniform(0.85, 1.15, 60)
    oz = rng.uniform(0.35, 0.85, 60)
    obstacle = np.column_stack((ox, oy, oz))

    pts = np.vstack((ground, obstacle)).astype(np.float32)
    g_out, o_out = segment_ground(pts, GroundSegConfig())

    assert np.all(g_out[:, 2] < 0.25)
    assert o_out.shape[0] >= 55


def test_ground_segmentation_keeps_smooth_steep_ramp_as_ground():
    # A clean 30-degree ramp must stay in ground_pts so slope analysis detects it.
    gx, gy = np.meshgrid(np.linspace(1.0, 4.0, 35), np.linspace(-1.0, 1.0, 25))
    gz = (gx - 1.0) * np.tan(np.deg2rad(30.0))
    ramp = np.column_stack((gx.ravel(), gy.ravel(), gz.ravel())).astype(np.float32)

    g_out, o_out = segment_ground(ramp, GroundSegConfig())
    assert g_out.shape[0] == ramp.shape[0]
    assert o_out.shape[0] == 0


def test_elevation_map_height_roughness_and_obstacles():
    cfg = ElevationMapConfig(
        resolution=0.5, width_m=10.0, height_m=10.0, origin_x=-5.0, origin_y=-5.0, height_ema_alpha=0.5
    )
    emap = ElevationMap(cfg)

    # First scan: cell around (0.25, 0.25) has z values [0.0, 0.2] -> mean=0.1, std>0
    pts1 = np.array([[0.2, 0.2, 0.0], [0.3, 0.3, 0.2]], dtype=np.float32)
    obs = np.array([[1.2, 1.2, 0.8]], dtype=np.float32)
    emap.update(pts1, obs)

    r, c, ok = emap.world_to_grid(np.array([[0.25, 0.25]]))
    assert ok[0]
    np.testing.assert_allclose(emap.height[r[0], c[0]], 0.1, atol=1e-5)
    assert emap.get_roughness()[r[0], c[0]] > 0.1

    ro, co, oko = emap.world_to_grid(np.array([[1.2, 1.2]]))
    assert oko[0]
    assert emap.obstacle_mask[ro[0], co[0]]

    # Second scan fuses with EMA alpha=0.5: 0.5*0.1 + 0.5*0.5 = 0.3
    pts2 = np.array([[0.25, 0.25, 0.5]], dtype=np.float32)
    emap.update(pts2)
    np.testing.assert_allclose(emap.height[r[0], c[0]], 0.3, atol=1e-5)
    assert emap.count[r[0], c[0]] == 3
