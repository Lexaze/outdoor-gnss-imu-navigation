"""Point cloud preprocessing module (Task 2.3).

Operations performed in order:
1. Remove NaN / infinite points.
2. Crop by Euclidean sensor range ``[min_range, max_range]``.
3. Crop vertical band ``[min_z, max_z]``.
4. Remove self-hits inside the robot's bounding box.
5. Voxel-grid centroid downsampling (pure vectorized NumPy).
"""

from dataclasses import dataclass
from typing import Dict, Tuple

import numpy as np


@dataclass
class PreprocessConfig:
    """Parameters controlling point cloud filtering and downsampling."""

    min_range: float = 0.6
    max_range: float = 20.0
    min_z: float = -2.0
    max_z: float = 3.0
    voxel_size: float = 0.15
    body_crop_x: Tuple[float, float] = (-0.55, 0.55)
    body_crop_y: Tuple[float, float] = (-0.40, 0.40)
    body_crop_z: Tuple[float, float] = (-0.60, 0.45)


def remove_invalid_points(points: np.ndarray) -> np.ndarray:
    """Return only rows where x, y, and z are all finite."""
    pts = np.asarray(points, dtype=np.float32)
    if pts.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError(f'Expected shape (N, 3), got {pts.shape}')
    mask = np.all(np.isfinite(pts), axis=1)
    return pts[mask]


def crop_range(points: np.ndarray, min_range: float, max_range: float) -> np.ndarray:
    """Keep points whose 3D Euclidean distance lies within ``[min_range, max_range]``."""
    if points.shape[0] == 0:
        return points
    dist_sq = np.sum(points.astype(np.float64) ** 2, axis=1)
    min_sq = float(min_range) ** 2
    max_sq = float(max_range) ** 2
    return points[(dist_sq >= min_sq) & (dist_sq <= max_sq)]


def crop_z(points: np.ndarray, min_z: float, max_z: float) -> np.ndarray:
    """Keep points with ``min_z <= z <= max_z``."""
    if points.shape[0] == 0:
        return points
    z = points[:, 2]
    return points[(z >= float(min_z)) & (z <= float(max_z))]


def crop_robot_body(
    points: np.ndarray,
    x_bounds: Tuple[float, float],
    y_bounds: Tuple[float, float],
    z_bounds: Tuple[float, float],
) -> np.ndarray:
    """Remove points falling inside the robot's axis-aligned bounding box."""
    if points.shape[0] == 0:
        return points
    in_x = (points[:, 0] >= x_bounds[0]) & (points[:, 0] <= x_bounds[1])
    in_y = (points[:, 1] >= y_bounds[0]) & (points[:, 1] <= y_bounds[1])
    in_z = (points[:, 2] >= z_bounds[0]) & (points[:, 2] <= z_bounds[1])
    return points[~(in_x & in_y & in_z)]


def voxel_downsample(points: np.ndarray, voxel_size: float) -> np.ndarray:
    """Downsample a point cloud by replacing each occupied voxel with its centroid."""
    if points.shape[0] == 0 or voxel_size <= 0.0:
        return points

    pts = points.astype(np.float64, copy=False)
    voxel_coords = np.floor(pts / float(voxel_size)).astype(np.int64)

    _, inverse, counts = np.unique(
        voxel_coords, axis=0, return_inverse=True, return_counts=True
    )

    n_voxels = counts.shape[0]
    centroids = np.empty((n_voxels, 3), dtype=np.float32)
    for axis in range(3):
        centroids[:, axis] = (
            np.bincount(inverse, weights=pts[:, axis], minlength=n_voxels) / counts
        )
    return centroids


def preprocess_point_cloud(
    points: np.ndarray,
    config: PreprocessConfig,
) -> Tuple[np.ndarray, Dict[str, int]]:
    """Run the full preprocessing pipeline and return ``(filtered_points, stats)``."""
    raw_count = int(len(points))
    pts = remove_invalid_points(points)
    after_valid = int(pts.shape[0])

    pts = crop_range(pts, config.min_range, config.max_range)
    pts = crop_z(pts, config.min_z, config.max_z)
    pts = crop_robot_body(pts, config.body_crop_x, config.body_crop_y, config.body_crop_z)
    after_crop = int(pts.shape[0])

    pts = voxel_downsample(pts, config.voxel_size)
    after_voxel = int(pts.shape[0])

    stats = {
        'raw': raw_count,
        'after_valid': after_valid,
        'after_crop': after_crop,
        'after_voxel': after_voxel,
    }
    return pts, stats
