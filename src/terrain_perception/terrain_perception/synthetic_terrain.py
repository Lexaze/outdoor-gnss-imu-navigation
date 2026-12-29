"""Synthetic 3D outdoor terrain generators for standalone testing and evaluation.

Two scenarios mirror the Project #4 rubric:
- ``dev``    : flat ground, moderate ramp (18 deg), steep slope (32 deg), rough
               rocky patch, sharp step ledge (0.30 m), and discrete obstacles.
- ``unseen`` : rolling sinusoidal hills, diagonal ridge, and offset boulders for
               generalization testing on terrain not used during tuning.
"""

from typing import Dict, Tuple

import numpy as np

from terrain_perception.traversability import (
    CLASS_DIFFICULT,
    CLASS_NON_TRAVERSABLE,
    CLASS_TRAVERSABLE,
)


def _sample_box_obstacle(
    rng: np.random.Generator,
    cx: float,
    cy: float,
    half_w: float,
    half_h: float,
    base_z: float,
    height: float,
    n_points: int = 350,
) -> np.ndarray:
    """Generate points on the sides and top surface of an axis-aligned obstacle box."""
    pts = []
    # Top face
    n_top = n_points // 3
    tx = rng.uniform(cx - half_w, cx + half_w, n_top)
    ty = rng.uniform(cy - half_h, cy + half_h, n_top)
    tz = np.full(n_top, base_z + height)
    pts.append(np.stack((tx, ty, tz), axis=1))

    # Four vertical walls
    n_wall = (n_points - n_top) // 4
    z_w = rng.uniform(base_z + 0.05, base_z + height, n_wall)
    pts.append(np.stack((np.full(n_wall, cx - half_w), rng.uniform(cy - half_h, cy + half_h, n_wall), z_w), axis=1))
    pts.append(np.stack((np.full(n_wall, cx + half_w), rng.uniform(cy - half_h, cy + half_h, n_wall), z_w), axis=1))
    pts.append(np.stack((rng.uniform(cx - half_w, cx + half_w, n_wall), np.full(n_wall, cy - half_h), z_w), axis=1))
    pts.append(np.stack((rng.uniform(cx - half_w, cx + half_w, n_wall), np.full(n_wall, cy + half_h), z_w), axis=1))
    return np.concatenate(pts, axis=0)


def generate_dev_terrain(
    seed: int = 42,
    spacing: float = 0.08,
    include_noise_artifacts: bool = True,
) -> Tuple[np.ndarray, Dict[str, Tuple[Tuple[float, float], Tuple[float, float], int]]]:
    """Generate the ``dev`` terrain cloud and labelled evaluation regions.

    Returns ``(points_xyz, regions)`` where each region maps
    ``name -> ((xmin, xmax), (ymin, ymax), expected_class)``.
    """
    rng = np.random.default_rng(seed)
    xs = np.arange(-12.0, 12.0, spacing)
    ys = np.arange(-12.0, 12.0, spacing)
    gx, gy = np.meshgrid(xs, ys)
    x = gx.ravel()
    y = gy.ravel()
    z = rng.normal(0.0, 0.008, size=x.shape)  # subtle sensor noise on flat ground

    # Moderate ramp (~18 deg) in x in [2, 6], y in [-4, 0]
    in_mod_ramp = (x >= 2.0) & (x <= 6.0) & (y >= -4.0) & (y <= 0.0)
    z[in_mod_ramp] += (x[in_mod_ramp] - 2.0) * np.tan(np.deg2rad(18.0))

    # Steep impassable slope (~32 deg) in x in [2, 6], y in [2, 6]
    in_steep = (x >= 2.0) & (x <= 6.0) & (y >= 2.0) & (y <= 6.0)
    z[in_steep] += (x[in_steep] - 2.0) * np.tan(np.deg2rad(32.0))

    # Rough rocky patch (std ~0.16 m) in x in [-8, -3], y in [2, 7]
    in_rough = (x >= -8.0) & (x <= -3.0) & (y >= 2.0) & (y <= 7.0)
    z[in_rough] += rng.normal(0.0, 0.16, size=np.sum(in_rough))

    # Sudden vertical step / ledge (+0.32 m plateau) in x in [-8, -3], y in [-7, -2]
    in_step = (x >= -8.0) & (x <= -3.0) & (y >= -7.0) & (y <= -2.0)
    z[in_step] += 0.32

    ground_cloud = np.stack((x, y, z), axis=1)

    # Discrete boulder / box obstacles
    obs1 = _sample_box_obstacle(rng, cx=8.0, cy=-1.0, half_w=0.6, half_h=0.6, base_z=0.0, height=1.1)
    obs2 = _sample_box_obstacle(rng, cx=-1.5, cy=-6.0, half_w=0.8, half_h=0.5, base_z=0.0, height=0.9)
    obs3 = _sample_box_obstacle(rng, cx=0.5, cy=8.0, half_w=0.7, half_h=0.7, base_z=0.0, height=1.2)

    clouds = [ground_cloud, obs1, obs2, obs3]

    if include_noise_artifacts:
        # Inject NaNs, robot self-hits, and out-of-range outliers to exercise preprocessing.
        nans = np.full((15, 3), np.nan)
        self_hits = np.column_stack(
            (
                rng.uniform(-0.4, 0.4, 40),
                rng.uniform(-0.3, 0.3, 40),
                rng.uniform(-0.3, 0.3, 40),
            )
        )
        far_pts = np.column_stack(
            (rng.uniform(25.0, 35.0, 30), rng.uniform(-5.0, 5.0, 30), np.zeros(30))
        )
        clouds.extend([nans, self_hits, far_pts])

    cloud = np.concatenate(clouds, axis=0).astype(np.float32)

    # Interior sub-regions (margin avoids boundary bleed during scoring).
    regions = {
        'flat_centre': ((-1.5, 1.0), (-1.5, 1.5), CLASS_TRAVERSABLE),
        'moderate_ramp_18deg': ((2.6, 5.4), (-3.4, -0.6), CLASS_DIFFICULT),
        'steep_slope_32deg': ((2.6, 5.4), (2.6, 5.4), CLASS_NON_TRAVERSABLE),
        'rough_patch': ((-7.4, -3.6), (2.6, 6.4), CLASS_NON_TRAVERSABLE),
        'step_ledge_edge': ((-3.3, -2.7), (-6.4, -2.6), CLASS_NON_TRAVERSABLE),
        'obstacle_box_1': ((7.5, 8.5), (-1.5, -0.5), CLASS_NON_TRAVERSABLE),
        'obstacle_box_2': ((-2.2, -0.8), (-6.4, -5.6), CLASS_NON_TRAVERSABLE),
    }
    return cloud, regions


def generate_unseen_terrain(
    seed: int = 123,
    spacing: float = 0.08,
) -> Tuple[np.ndarray, Dict[str, Tuple[Tuple[float, float], Tuple[float, float], int]]]:
    """Generate an unseen generalization terrain with different geometry and layout."""
    rng = np.random.default_rng(seed)
    xs = np.arange(-12.0, 12.0, spacing)
    ys = np.arange(-12.0, 12.0, spacing)
    gx, gy = np.meshgrid(xs, ys)
    x = gx.ravel()
    y = gy.ravel()

    # Smooth flat corridor along y in [-2, 2], x in [-10, 4]
    z = rng.normal(0.0, 0.008, size=x.shape)

    # Gentle rolling hill across x in [4, 10], y in [-8, 8]
    in_roll = (x >= 4.0) & (x <= 10.0) & (y >= -8.0) & (y <= 8.0)
    # Peak slope of 0.14 * (2*pi/5) ~= 10 deg -> traversable rolling terrain
    z[in_roll] += 0.14 * np.sin((x[in_roll] - 4.0) * (2.0 * np.pi / 5.0))

    # Steep diagonal embankment (35 deg) in the northern quadrant
    dist_emb = (x + y - 5.0) / np.sqrt(2.0)
    in_emb = (dist_emb >= 0.0) & (dist_emb <= 2.5) & (y >= 3.0) & (x >= -5.0)
    z[in_emb] += dist_emb[in_emb] * np.tan(np.deg2rad(35.0))

    # Gravel/rubble patch (moderate roughness, std ~0.075 m -> difficult)
    in_gravel = (x >= -9.0) & (x <= -4.0) & (y >= -8.0) & (y <= -3.0)
    z[in_gravel] += rng.normal(0.0, 0.075, size=np.sum(in_gravel))

    ground_cloud = np.stack((x, y, z), axis=1)
    obs1 = _sample_box_obstacle(rng, cx=-6.0, cy=5.0, half_w=0.65, half_h=0.65, base_z=0.0, height=1.0)
    obs2 = _sample_box_obstacle(rng, cx=6.0, cy=-5.0, half_w=0.55, half_h=0.80, base_z=0.0, height=1.0)

    cloud = np.concatenate([ground_cloud, obs1, obs2], axis=0).astype(np.float32)

    regions = {
        'flat_corridor': ((-4.0, 3.0), (-1.5, 1.5), CLASS_TRAVERSABLE),
        'rolling_hill_gentle': ((4.5, 9.5), (-2.0, 2.0), CLASS_TRAVERSABLE),
        'gravel_moderate_rough': ((-8.4, -4.6), (-7.4, -3.6), CLASS_DIFFICULT),
        'obstacle_north': ((-6.5, -5.5), (4.5, 5.5), CLASS_NON_TRAVERSABLE),
        'obstacle_southeast': ((5.5, 6.5), (-5.7, -4.3), CLASS_NON_TRAVERSABLE),
    }
    return cloud, regions
