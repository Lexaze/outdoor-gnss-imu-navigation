"""End-to-end pure-NumPy terrain perception pipeline wrapper.

Connects:
    preprocessing -> ground_segmentation -> elevation_map -> traversability
so both the ROS 2 node and offline tests/evaluation share the exact same logic.
"""

from dataclasses import dataclass, field
from typing import Dict, Optional, Tuple

import numpy as np

from terrain_perception.elevation_map import ElevationMap, ElevationMapConfig
from terrain_perception.ground_segmentation import GroundSegConfig, segment_ground
from terrain_perception.preprocessing import PreprocessConfig, preprocess_point_cloud
from terrain_perception.traversability import (
    TerrainFeatures,
    TraversabilityConfig,
    analyze_terrain,
)


@dataclass
class PipelineConfig:
    """Combined configuration for all stages of the terrain perception pipeline."""

    preprocess: PreprocessConfig = field(default_factory=PreprocessConfig)
    ground_seg: GroundSegConfig = field(default_factory=GroundSegConfig)
    elevation: ElevationMapConfig = field(default_factory=ElevationMapConfig)
    traversability: TraversabilityConfig = field(default_factory=TraversabilityConfig)


@dataclass
class PipelineOutput:
    """Intermediate clouds and analyzed terrain grids produced by one update."""

    filtered_points: np.ndarray
    ground_points: np.ndarray
    obstacle_points: np.ndarray
    features: TerrainFeatures
    stats: Dict[str, int]


class TerrainPipeline:
    """Stateful terrain mapping pipeline accumulating LiDAR scans over time."""

    def __init__(self, config: Optional[PipelineConfig] = None):
        self.config = config if config is not None else PipelineConfig()
        self.elevation_map = ElevationMap(self.config.elevation)

    def reset(self) -> None:
        """Reset the accumulated elevation map."""
        self.elevation_map.reset()

    def process_scan(
        self,
        raw_points: np.ndarray,
        sensor_to_world_fn=None,
    ) -> PipelineOutput:
        """Process one LiDAR scan.

        Parameters
        ----------
        raw_points:
            ``(N, 3)`` array in the LiDAR sensor frame.
        sensor_to_world_fn:
            Optional callable mapping ``(M, 3)`` sensor-frame points into the
            persistent map frame (e.g. ``odom`` or ``map``) after preprocessing.
        """
        filtered, stats = preprocess_point_cloud(raw_points, self.config.preprocess)

        if sensor_to_world_fn is not None and filtered.shape[0] > 0:
            filtered_world = sensor_to_world_fn(filtered)
        else:
            filtered_world = filtered

        ground, obstacles = segment_ground(filtered_world, self.config.ground_seg)
        self.elevation_map.update(ground, obstacles)
        features = analyze_terrain(self.elevation_map, self.config.traversability)

        stats.update(
            {
                'ground': int(ground.shape[0]),
                'obstacles': int(obstacles.shape[0]),
            }
        )
        stats.update(features.summary())

        return PipelineOutput(
            filtered_points=filtered_world,
            ground_points=ground,
            obstacle_points=obstacles,
            features=features,
            stats=stats,
        )

    def analyze_only(self) -> TerrainFeatures:
        """Recompute terrain features from the currently accumulated elevation map."""
        return analyze_terrain(self.elevation_map, self.config.traversability)


def make_config_from_params(params: Dict[str, object]) -> PipelineConfig:
    """Build a ``PipelineConfig`` from a flat ROS parameter dictionary."""
    return PipelineConfig(
        preprocess=PreprocessConfig(
            min_range=float(params['min_range']),
            max_range=float(params['max_range']),
            min_z=float(params['min_z']),
            max_z=float(params['max_z']),
            voxel_size=float(params['voxel_size']),
            body_crop_x=tuple(float(v) for v in params['body_crop_x']),
            body_crop_y=tuple(float(v) for v in params['body_crop_y']),
            body_crop_z=tuple(float(v) for v in params['body_crop_z']),
        ),
        ground_seg=GroundSegConfig(
            cell_size=float(params['ground_cell_size']),
            height_threshold=float(params['ground_height_threshold']),
            max_slope_deg=float(params['ground_max_slope_deg']),
            min_obstacle_height=float(params['min_obstacle_height']),
        ),
        elevation=ElevationMapConfig(
            resolution=float(params['map_resolution']),
            width_m=float(params['map_width_m']),
            height_m=float(params['map_height_m']),
            origin_x=float(params['map_origin_x']),
            origin_y=float(params['map_origin_y']),
            height_ema_alpha=float(params['height_ema_alpha']),
            min_points_per_cell=int(params['min_points_per_cell']),
        ),
        traversability=TraversabilityConfig(
            safe_slope_deg=float(params['safe_slope_deg']),
            max_slope_deg=float(params['max_slope_deg']),
            safe_roughness_m=float(params['safe_roughness_m']),
            max_roughness_m=float(params['max_roughness_m']),
            safe_step_m=float(params['safe_step_m']),
            max_step_m=float(params['max_step_m']),
            slope_weight=float(params['slope_weight']),
            roughness_weight=float(params['roughness_weight']),
            step_weight=float(params['step_weight']),
            obstacle_inflation_cells=int(params['obstacle_inflation_cells']),
        ),
    )
