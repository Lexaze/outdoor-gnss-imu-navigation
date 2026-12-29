"""Ground vs. obstacle segmentation for 3D LiDAR point clouds (Task 2.4).

Uses a coarse 2D spatial grid with a two-stage test that handles both flat/bumpy
ground with obstacles and steep continuous ramps:
1. For each coarse cell, estimate a low-height reference ``z_ref`` (10th
   percentile when enough points exist, otherwise minimum ``z``).
2. If a cell contains enough points and fits a local plane with small residual
   and tilt ``<= max_slope_deg`` (e.g. a smooth ramp), classify points close to
   that plane as ground. Otherwise (e.g. ground + boulder/wall), classify points
   within ``height_threshold`` above ``z_ref`` as ground and higher points as
   obstacles.
"""

from dataclasses import dataclass
from typing import Tuple

import numpy as np


@dataclass
class GroundSegConfig:
    """Parameters controlling coarse-grid ground segmentation."""

    cell_size: float = 0.50
    height_threshold: float = 0.25
    max_slope_deg: float = 35.0
    min_obstacle_height: float = 0.22
    plane_residual_threshold: float = 0.08
    min_points_for_plane: int = 6


def segment_ground(
    points: np.ndarray,
    config: GroundSegConfig,
) -> Tuple[np.ndarray, np.ndarray]:
    """Split ``(N, 3)`` points into ``(ground_points, obstacle_points)``."""
    pts = np.asarray(points, dtype=np.float32)
    if pts.shape[0] == 0:
        empty = np.empty((0, 3), dtype=np.float32)
        return empty, empty

    cell_size = float(config.cell_size)
    if cell_size <= 0.0:
        raise ValueError('cell_size must be positive')

    ix = np.floor(pts[:, 0] / cell_size).astype(np.int64)
    iy = np.floor(pts[:, 1] / cell_size).astype(np.int64)
    cell_keys = np.stack((ix, iy), axis=1)

    _, inverse, counts = np.unique(
        cell_keys, axis=0, return_inverse=True, return_counts=True
    )

    order = np.argsort(inverse, kind='stable')
    sorted_inv = inverse[order]
    split_indices = np.flatnonzero(np.diff(sorted_inv)) + 1
    groups = np.split(order, split_indices)

    is_ground = np.zeros(pts.shape[0], dtype=bool)
    height_thr = float(config.height_threshold)
    obs_thr = float(config.min_obstacle_height)
    plane_res_thr = float(config.plane_residual_threshold)
    cos_max_slope = float(np.cos(np.deg2rad(config.max_slope_deg)))

    for grp in groups:
        cell_pts = pts[grp].astype(np.float64)
        z = cell_pts[:, 2]

        # Robust low-elevation reference inside this coarse cell.
        z_ref = float(np.percentile(z, 10)) if grp.size >= 5 else float(np.min(z))

        # Check whether the cell looks like a single tilted ground plane (ramp).
        use_plane = False
        if grp.size >= config.min_points_for_plane:
            centroid = np.mean(cell_pts, axis=0)
            centered = cell_pts - centroid
            cov = (centered.T @ centered) / max(grp.size - 1, 1)
            eigvals, eigvecs = np.linalg.eigh(cov)
            normal = eigvecs[:, 0]
            if normal[2] < 0.0:
                normal = -normal
            residuals = np.abs(centered @ normal)
            # Only accept a plane when the whole cell is close to planar and not a wall.
            if normal[2] >= cos_max_slope and float(np.max(residuals)) <= max(
                plane_res_thr, 0.5 * obs_thr
            ):
                is_ground[grp] = residuals <= max(plane_res_thr, height_thr * 0.5)
                use_plane = True

        if not use_plane:
            dz = z - z_ref
            is_ground[grp] = dz <= height_thr

    ground_pts = pts[is_ground]
    obstacle_pts = pts[~is_ground]
    return ground_pts, obstacle_pts
