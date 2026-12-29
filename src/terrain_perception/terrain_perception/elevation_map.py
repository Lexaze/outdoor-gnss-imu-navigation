"""Persistent 2D elevation map built from segmented 3D point clouds (Task 2.5).

Uses the exact ROS ``nav_msgs/msg/OccupancyGrid`` array convention:
- ``shape == (height_cells, width_cells)``
- axis 0 (row) corresponds to world Y, starting at ``origin_y``
- axis 1 (col) corresponds to world X, starting at ``origin_x``
"""

from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np


@dataclass
class ElevationMapConfig:
    """Geometry and fusion parameters for the 2D elevation grid."""

    resolution: float = 0.20
    width_m: float = 40.0
    height_m: float = 40.0
    origin_x: float = -20.0
    origin_y: float = -20.0
    height_ema_alpha: float = 0.35
    min_points_per_cell: int = 1

    @property
    def width_cells(self) -> int:
        return int(round(self.width_m / self.resolution))

    @property
    def height_cells(self) -> int:
        return int(round(self.height_m / self.resolution))


class ElevationMap:
    """Accumulates ground heights, height variance (roughness), and obstacle flags."""

    def __init__(self, config: ElevationMapConfig):
        if config.resolution <= 0.0:
            raise ValueError('resolution must be positive')
        if not (0.0 < config.height_ema_alpha <= 1.0):
            raise ValueError('height_ema_alpha must lie in (0, 1]')

        self.config = config
        self.height_cells = config.height_cells
        self.width_cells = config.width_cells
        shape = (self.height_cells, self.width_cells)

        # Elevation estimate (NaN = unobserved)
        self.height = np.full(shape, np.nan, dtype=np.float32)
        # Running statistics for within-cell height variance (Welford-style batch merge)
        self.mean_z = np.zeros(shape, dtype=np.float64)
        self.m2_z = np.zeros(shape, dtype=np.float64)
        self.count = np.zeros(shape, dtype=np.int32)
        # Track min/max z per cell for local height variation
        self.min_z = np.full(shape, np.nan, dtype=np.float32)
        self.max_z = np.full(shape, np.nan, dtype=np.float32)
        # Number of segmented non-ground obstacle points falling in each cell
        self.obstacle_count = np.zeros(shape, dtype=np.int32)

    def reset(self) -> None:
        """Clear all accumulated elevation and obstacle observations."""
        self.height.fill(np.nan)
        self.mean_z.fill(0.0)
        self.m2_z.fill(0.0)
        self.count.fill(0)
        self.min_z.fill(np.nan)
        self.max_z.fill(np.nan)
        self.obstacle_count.fill(0)

    def world_to_grid(self, points_xy: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Convert ``(N, 2+)`` world coordinates to ``(rows, cols, in_bounds_mask)``."""
        res = float(self.config.resolution)
        cols = np.floor((points_xy[:, 0] - self.config.origin_x) / res).astype(np.int64)
        rows = np.floor((points_xy[:, 1] - self.config.origin_y) / res).astype(np.int64)
        valid = (
            (rows >= 0)
            & (rows < self.height_cells)
            & (cols >= 0)
            & (cols < self.width_cells)
        )
        return rows, cols, valid

    def grid_to_world(self, rows: np.ndarray, cols: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Return world ``(x, y)`` coordinates of grid cell centres."""
        res = float(self.config.resolution)
        x = self.config.origin_x + (np.asarray(cols, dtype=np.float64) + 0.5) * res
        y = self.config.origin_y + (np.asarray(rows, dtype=np.float64) + 0.5) * res
        return x, y

    @property
    def valid_mask(self) -> np.ndarray:
        """Boolean mask of cells with at least ``min_points_per_cell`` ground hits."""
        return (self.count >= self.config.min_points_per_cell) & np.isfinite(self.height)

    @property
    def obstacle_mask(self) -> np.ndarray:
        """Boolean mask of cells containing segmented non-ground obstacle points."""
        return self.obstacle_count > 0

    def get_roughness(self) -> np.ndarray:
        """Return per-cell height standard deviation (m); NaN where fewer than 2 points."""
        roughness = np.full(self.height.shape, np.nan, dtype=np.float32)
        enough = self.count >= 2
        if np.any(enough):
            var = np.maximum(self.m2_z[enough] / (self.count[enough] - 1), 0.0)
            roughness[enough] = np.sqrt(var).astype(np.float32)
        # Single-point cells have zero observed within-cell spread.
        single = self.count == 1
        roughness[single] = 0.0
        return roughness

    def get_height_variation(self) -> np.ndarray:
        """Return per-cell ``max_z - min_z`` (m); NaN where unobserved."""
        variation = np.full(self.height.shape, np.nan, dtype=np.float32)
        valid = self.count >= 1
        variation[valid] = (self.max_z[valid] - self.min_z[valid]).astype(np.float32)
        return variation

    def update(
        self,
        ground_points: np.ndarray,
        obstacle_points: Optional[np.ndarray] = None,
    ) -> None:
        """Fuse new ground and optional obstacle points into the persistent grid."""
        if ground_points is not None and len(ground_points) > 0:
            gpts = np.asarray(ground_points, dtype=np.float64)
            rows, cols, in_bounds = self.world_to_grid(gpts)
            rows = rows[in_bounds]
            cols = cols[in_bounds]
            z_vals = gpts[in_bounds, 2]

            if z_vals.size > 0:
                flat_idx = rows * self.width_cells + cols
                unique_idx, inverse, batch_counts = np.unique(
                    flat_idx, return_inverse=True, return_counts=True
                )
                batch_sum = np.bincount(inverse, weights=z_vals)
                batch_mean = batch_sum / batch_counts

                # Within-batch M2 = sum((z - batch_mean)^2)
                centered = z_vals - batch_mean[inverse]
                batch_m2 = np.bincount(inverse, weights=centered * centered)

                batch_min = np.full(unique_idx.shape[0], np.inf, dtype=np.float64)
                batch_max = np.full(unique_idx.shape[0], -np.inf, dtype=np.float64)
                np.minimum.at(batch_min, inverse, z_vals)
                np.maximum.at(batch_max, inverse, z_vals)

                u_rows = unique_idx // self.width_cells
                u_cols = unique_idx % self.width_cells

                old_n = self.count[u_rows, u_cols].astype(np.float64)
                old_mean = self.mean_z[u_rows, u_cols]
                old_m2 = self.m2_z[u_rows, u_cols]
                new_n = old_n + batch_counts

                # Parallel Welford merge between existing cell stats and incoming batch.
                delta = batch_mean - old_mean
                new_mean = old_mean + delta * (batch_counts / new_n)
                new_m2 = old_m2 + batch_m2 + (delta * delta) * (old_n * batch_counts / new_n)

                self.mean_z[u_rows, u_cols] = new_mean
                self.m2_z[u_rows, u_cols] = new_m2
                self.count[u_rows, u_cols] = new_n.astype(np.int32)

                # EMA elevation update for responsiveness to updated observations.
                alpha = float(self.config.height_ema_alpha)
                first_hit = old_n == 0
                prev_h = self.height[u_rows, u_cols].astype(np.float64)
                updated_h = np.where(
                    first_hit, batch_mean, (1.0 - alpha) * prev_h + alpha * batch_mean
                )
                self.height[u_rows, u_cols] = updated_h.astype(np.float32)

                # Min / max height tracking.
                prev_min = self.min_z[u_rows, u_cols]
                prev_max = self.max_z[u_rows, u_cols]
                self.min_z[u_rows, u_cols] = np.where(
                    first_hit, batch_min, np.minimum(prev_min, batch_min)
                ).astype(np.float32)
                self.max_z[u_rows, u_cols] = np.where(
                    first_hit, batch_max, np.maximum(prev_max, batch_max)
                ).astype(np.float32)

        if obstacle_points is not None and len(obstacle_points) > 0:
            opts = np.asarray(obstacle_points, dtype=np.float64)
            rows, cols, in_bounds = self.world_to_grid(opts)
            if np.any(in_bounds):
                np.add.at(self.obstacle_count, (rows[in_bounds], cols[in_bounds]), 1)
