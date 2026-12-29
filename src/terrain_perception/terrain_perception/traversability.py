"""Terrain feature analysis and traversability classification (Tasks 2.6, 2.7).

From an ``ElevationMap``, computes:
- Slope (degrees) via valid-neighbour finite differences (no NaN bleed at borders)
- Roughness (metres) from within-cell ground height standard deviation
- Step height / surface discontinuity (metres) as max ``|Δz|`` to 8-connected neighbours
- Height variation (metres) as per-cell ``max_z - min_z``

Classifies every cell using the Nav2 ``OccupancyGrid`` convention:
- ``-1``     : unknown (unobserved)
- ``0``      : traversable (safe)
- ``1..99``  : difficult (cost proportional to weighted slope/roughness/step risk)
- ``100``    : non-traversable (steep, very rough, ledge/step, or discrete obstacle)
"""

from dataclasses import dataclass
from typing import Dict

import numpy as np
from scipy.ndimage import binary_dilation

from terrain_perception.elevation_map import ElevationMap

CLASS_UNKNOWN = -1
CLASS_TRAVERSABLE = 0
CLASS_DIFFICULT = 1
CLASS_NON_TRAVERSABLE = 2


@dataclass
class TraversabilityConfig:
    """Thresholds and weights tuned conservatively for the Clearpath Husky A200."""

    safe_slope_deg: float = 12.0
    max_slope_deg: float = 25.0
    safe_roughness_m: float = 0.04
    max_roughness_m: float = 0.12
    safe_step_m: float = 0.08
    max_step_m: float = 0.20
    slope_weight: float = 0.45
    roughness_weight: float = 0.30
    step_weight: float = 0.25
    obstacle_inflation_cells: int = 1


@dataclass
class TerrainFeatures:
    """Per-cell terrain analysis arrays and final traversability maps."""

    elevation: np.ndarray
    slope_deg: np.ndarray
    roughness_m: np.ndarray
    step_m: np.ndarray
    height_variation_m: np.ndarray
    valid_mask: np.ndarray
    obstacle_mask: np.ndarray
    risk_score: np.ndarray
    traversability_cost: np.ndarray
    traversability_class: np.ndarray

    def summary(self) -> Dict[str, int]:
        """Return cell counts per traversability class."""
        return {
            'unknown': int(np.sum(self.traversability_class == CLASS_UNKNOWN)),
            'traversable': int(np.sum(self.traversability_class == CLASS_TRAVERSABLE)),
            'difficult': int(np.sum(self.traversability_class == CLASS_DIFFICULT)),
            'non_traversable': int(np.sum(self.traversability_class == CLASS_NON_TRAVERSABLE)),
        }


def compute_slope_deg(height: np.ndarray, valid_mask: np.ndarray, resolution: float) -> np.ndarray:
    """Compute terrain slope in degrees using central/one-sided valid differences."""
    h_cells, w_cells = height.shape
    slope = np.full((h_cells, w_cells), np.nan, dtype=np.float32)
    valid = np.asarray(valid_mask, dtype=bool)
    h = np.asarray(height, dtype=np.float64)
    res = float(resolution)

    # Pad height and validity so shifts are clean and bounds-safe.
    hp = np.pad(h, 1, mode='constant', constant_values=np.nan)
    vp = np.pad(valid, 1, mode='constant', constant_values=False)

    h_left, h_right = hp[1:-1, :-2], hp[1:-1, 2:]
    v_left, v_right = vp[1:-1, :-2], vp[1:-1, 2:]

    h_down, h_up = hp[:-2, 1:-1], hp[2:, 1:-1]
    v_down, v_up = vp[:-2, 1:-1], vp[2:, 1:-1]

    dz_dx = np.zeros_like(h)
    both_x = valid & v_left & v_right
    right_only = valid & ~v_left & v_right
    left_only = valid & v_left & ~v_right
    dz_dx[both_x] = (h_right[both_x] - h_left[both_x]) / (2.0 * res)
    dz_dx[right_only] = (h_right[right_only] - h[right_only]) / res
    dz_dx[left_only] = (h[left_only] - h_left[left_only]) / res

    dz_dy = np.zeros_like(h)
    both_y = valid & v_down & v_up
    up_only = valid & ~v_down & v_up
    down_only = valid & v_down & ~v_up
    dz_dy[both_y] = (h_up[both_y] - h_down[both_y]) / (2.0 * res)
    dz_dy[up_only] = (h_up[up_only] - h[up_only]) / res
    dz_dy[down_only] = (h[down_only] - h_down[down_only]) / res

    grad = np.hypot(dz_dx, dz_dy)
    slope[valid] = np.rad2deg(np.arctan(grad[valid])).astype(np.float32)
    return slope


def compute_step_height(height: np.ndarray, valid_mask: np.ndarray) -> np.ndarray:
    """Compute max absolute elevation difference to valid 8-connected neighbours."""
    h_cells, w_cells = height.shape
    step = np.full((h_cells, w_cells), np.nan, dtype=np.float32)
    valid = np.asarray(valid_mask, dtype=bool)
    h = np.asarray(height, dtype=np.float64)

    hp = np.pad(h, 1, mode='constant', constant_values=np.nan)
    vp = np.pad(valid, 1, mode='constant', constant_values=False)

    max_diff = np.zeros_like(h)
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            if dr == 0 and dc == 0:
                continue
            r0, r1 = 1 + dr, 1 + dr + h_cells
            c0, c1 = 1 + dc, 1 + dc + w_cells
            both = valid & vp[r0:r1, c0:c1]
            if np.any(both):
                diff = np.abs(h[both] - hp[r0:r1, c0:c1][both])
                max_diff[both] = np.maximum(max_diff[both], diff)

    step[valid] = max_diff[valid].astype(np.float32)
    return step


def _ramp_risk(values: np.ndarray, safe_val: float, max_val: float) -> np.ndarray:
    """Normalize a feature linearly from 0 (at ``safe_val``) to 1 (at ``max_val``)."""
    if max_val <= safe_val:
        return (values > safe_val).astype(np.float64)
    return np.clip((values - safe_val) / (max_val - safe_val), 0.0, 1.0)


def analyze_terrain(
    elevation_map: ElevationMap,
    config: TraversabilityConfig,
) -> TerrainFeatures:
    """Analyze an ``ElevationMap`` and produce slope, roughness, step, and cost maps."""
    height = elevation_map.height
    valid = elevation_map.valid_mask
    obstacle = elevation_map.obstacle_mask
    res = elevation_map.config.resolution

    slope_deg = compute_slope_deg(height, valid, res)
    roughness_m = elevation_map.get_roughness()
    step_m = compute_step_height(height, valid)
    height_var_m = elevation_map.get_height_variation()

    shape = height.shape
    risk = np.full(shape, np.nan, dtype=np.float32)
    cost = np.full(shape, -1, dtype=np.int8)
    cls = np.full(shape, CLASS_UNKNOWN, dtype=np.int8)

    if np.any(valid):
        s_val = slope_deg[valid].astype(np.float64)
        r_val = np.nan_to_num(roughness_m[valid].astype(np.float64), nan=0.0)
        st_val = step_m[valid].astype(np.float64)

        s_risk = _ramp_risk(s_val, config.safe_slope_deg, config.max_slope_deg)
        r_risk = _ramp_risk(r_val, config.safe_roughness_m, config.max_roughness_m)
        st_risk = _ramp_risk(st_val, config.safe_step_m, config.max_step_m)

        w_sum = config.slope_weight + config.roughness_weight + config.step_weight
        if w_sum <= 0.0:
            raise ValueError('Sum of traversability weights must be positive')

        combined = (
            config.slope_weight * s_risk
            + config.roughness_weight * r_risk
            + config.step_weight * st_risk
        ) / w_sum

        is_lethal_terrain = (
            (s_val > config.max_slope_deg)
            | (r_val > config.max_roughness_m)
            | (st_val > config.max_step_m)
        )
        is_safe = (
            (s_val <= config.safe_slope_deg)
            & (r_val <= config.safe_roughness_m)
            & (st_val <= config.safe_step_m)
            & (~is_lethal_terrain)
        )

        local_cost = np.rint(1.0 + 98.0 * combined).astype(np.int16)
        local_cost = np.clip(local_cost, 1, 99)
        local_cost[is_safe] = 0
        local_cost[is_lethal_terrain] = 100

        local_cls = np.full(local_cost.shape, CLASS_DIFFICULT, dtype=np.int8)
        local_cls[is_safe] = CLASS_TRAVERSABLE
        local_cls[is_lethal_terrain] = CLASS_NON_TRAVERSABLE

        risk[valid] = np.where(is_lethal_terrain, 1.0, combined).astype(np.float32)
        cost[valid] = local_cost.astype(np.int8)
        cls[valid] = local_cls

    # Discrete non-ground obstacles are always non-traversable (cost 100).
    lethal_mask = (cls == CLASS_NON_TRAVERSABLE) | obstacle
    if config.obstacle_inflation_cells > 0 and np.any(obstacle):
        inflated_obstacles = binary_dilation(
            obstacle, iterations=int(config.obstacle_inflation_cells)
        )
        lethal_mask = lethal_mask | inflated_obstacles

    if np.any(lethal_mask):
        cost[lethal_mask] = 100
        cls[lethal_mask] = CLASS_NON_TRAVERSABLE
        risk[lethal_mask] = 1.0

    return TerrainFeatures(
        elevation=height.copy(),
        slope_deg=slope_deg,
        roughness_m=roughness_m,
        step_m=step_m,
        height_variation_m=height_var_m,
        valid_mask=valid.copy(),
        obstacle_mask=obstacle.copy(),
        risk_score=risk,
        traversability_cost=cost,
        traversability_class=cls,
    )
