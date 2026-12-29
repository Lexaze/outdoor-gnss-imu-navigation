#!/usr/bin/env python3
"""ROS 2 node wrapping the Person 2 terrain perception pipeline (Tasks 2.2-2.7).

Subscribes to a 3D LiDAR ``sensor_msgs/msg/PointCloud2`` stream, optionally
transforms points into ``target_frame`` (e.g. ``odom`` or ``map``) via TF2, and
publishes:
- filtered / ground / obstacle point clouds (for RViz inspection)
- ``/elevation_map`` (normalized OccupancyGrid for RViz)
- ``/terrain/slope_map`` (normalized OccupancyGrid for RViz)
- ``/terrain/roughness_map`` (normalized OccupancyGrid for RViz)
- ``/traversability_map`` (OccupancyGrid: 0 free, 1-99 costly, 100 lethal, -1 unknown)
"""

import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

from terrain_perception.cloud_utils import (
    array_to_occupancy_grid,
    pointcloud2_to_xyz,
    scalar_grid_to_cost,
    transform_points,
    xyz_to_pointcloud2,
)
from terrain_perception.pipeline import TerrainPipeline, make_config_from_params


class TerrainPerceptionNode(Node):
    """Converts 3D LiDAR scans into persistent elevation and traversability maps."""

    def __init__(self):
        super().__init__('terrain_perception_node')
        params = self._declare_and_read_params()

        self.input_cloud_topic = str(params['input_cloud_topic'])
        self.target_frame = str(params['target_frame'])
        self.use_tf = bool(params['use_tf'])
        self.allow_tf_fallback = bool(params['allow_tf_fallback'])
        self.tf_timeout_sec = float(params['tf_timeout_sec'])
        self.publish_period = 1.0 / max(float(params['publish_rate_hz']), 0.1)

        pipeline_cfg = make_config_from_params(params)
        self.pipeline = TerrainPipeline(pipeline_cfg)
        self._last_map_pub_time = 0.0
        self._scan_count = 0
        self._warned_tf = False

        # TF2 listener for transforming scans into the persistent world/odom frame.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # LiDAR QoS: compatible with Gazebo / hardware drivers using BEST_EFFORT.
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        # Map QoS: transient local so late-joining RViz/Nav2 immediately receives latest map.
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.sub_cloud = self.create_subscription(
            PointCloud2, self.input_cloud_topic, self._on_cloud, sensor_qos
        )

        self.pub_filtered = self.create_publisher(
            PointCloud2, str(params['filtered_cloud_topic']), 5
        )
        self.pub_ground = self.create_publisher(
            PointCloud2, str(params['ground_cloud_topic']), 5
        )
        self.pub_obstacles = self.create_publisher(
            PointCloud2, str(params['obstacle_cloud_topic']), 5
        )
        self.pub_elevation = self.create_publisher(
            OccupancyGrid, str(params['elevation_map_topic']), map_qos
        )
        self.pub_traversability = self.create_publisher(
            OccupancyGrid, str(params['traversability_map_topic']), map_qos
        )
        self.pub_slope = self.create_publisher(
            OccupancyGrid, str(params['slope_map_topic']), map_qos
        )
        self.pub_roughness = self.create_publisher(
            OccupancyGrid, str(params['roughness_map_topic']), map_qos
        )

        self.get_logger().info(
            f'terrain_perception_node started: input={self.input_cloud_topic}, '
            f'target_frame={self.target_frame}, '
            f'grid={pipeline_cfg.elevation.width_m}x{pipeline_cfg.elevation.height_m}m '
            f'@ {pipeline_cfg.elevation.resolution}m/cell'
        )

    def _declare_and_read_params(self) -> dict:
        defaults = {
            'input_cloud_topic': '/points',
            'filtered_cloud_topic': '/terrain/points_filtered',
            'ground_cloud_topic': '/terrain/points_ground',
            'obstacle_cloud_topic': '/terrain/points_obstacles',
            'elevation_map_topic': '/elevation_map',
            'traversability_map_topic': '/traversability_map',
            'slope_map_topic': '/terrain/slope_map',
            'roughness_map_topic': '/terrain/roughness_map',
            'target_frame': 'odom',
            'use_tf': True,
            'allow_tf_fallback': True,
            'tf_timeout_sec': 0.1,
            'min_range': 0.6,
            'max_range': 20.0,
            'min_z': -2.0,
            'max_z': 3.0,
            'voxel_size': 0.15,
            'body_crop_x': [-0.55, 0.55],
            'body_crop_y': [-0.40, 0.40],
            'body_crop_z': [-0.60, 0.45],
            'ground_cell_size': 0.50,
            'ground_height_threshold': 0.25,
            'ground_max_slope_deg': 35.0,
            'min_obstacle_height': 0.22,
            'map_resolution': 0.20,
            'map_width_m': 40.0,
            'map_height_m': 40.0,
            'map_origin_x': -20.0,
            'map_origin_y': -20.0,
            'height_ema_alpha': 0.35,
            'min_points_per_cell': 1,
            'safe_slope_deg': 12.0,
            'max_slope_deg': 25.0,
            'safe_roughness_m': 0.04,
            'max_roughness_m': 0.12,
            'safe_step_m': 0.08,
            'max_step_m': 0.20,
            'slope_weight': 0.45,
            'roughness_weight': 0.30,
            'step_weight': 0.25,
            'obstacle_inflation_cells': 1,
            'publish_rate_hz': 5.0,
        }
        values = {}
        for name, default in defaults.items():
            self.declare_parameter(name, default)
            values[name] = self.get_parameter(name).value
        return values

    def _resolve_transform(self, source_frame: str, stamp):
        """Return ``(output_frame, transform_fn_or_None)`` for the incoming cloud."""
        if not self.use_tf or not source_frame or source_frame == self.target_frame:
            return source_frame or self.target_frame, None

        try:
            tf = self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                stamp,
                timeout=Duration(seconds=self.tf_timeout_sec),
            )
            t = tf.transform.translation
            q = tf.transform.rotation
            trans = np.array([t.x, t.y, t.z], dtype=np.float64)
            quat = np.array([q.x, q.y, q.z, q.w], dtype=np.float64)
            self._warned_tf = False
            return self.target_frame, lambda pts: transform_points(pts, trans, quat)
        except TransformException as exc:
            if self.allow_tf_fallback:
                if not self._warned_tf:
                    self.get_logger().warning(
                        f"TF {source_frame} -> {self.target_frame} unavailable ({exc}); "
                        f"falling back to sensor frame '{source_frame}'."
                    )
                    self._warned_tf = True
                return source_frame, None
            self.get_logger().warning(
                f'Dropping cloud because TF {source_frame} -> {self.target_frame} '
                f'failed: {exc}'
            )
            return None, None

    def _on_cloud(self, msg: PointCloud2) -> None:
        try:
            raw_pts = pointcloud2_to_xyz(msg)
        except ValueError as exc:
            self.get_logger().error(f'Invalid PointCloud2 message: {exc}')
            return

        out_frame, transform_fn = self._resolve_transform(msg.header.frame_id, msg.header.stamp)
        if out_frame is None:
            return

        output = self.pipeline.process_scan(raw_pts, sensor_to_world_fn=transform_fn)
        self._scan_count += 1

        # Always publish debug clouds so RViz shows live segmentation.
        self.pub_filtered.publish(
            xyz_to_pointcloud2(output.filtered_points, msg.header, frame_id=out_frame)
        )
        self.pub_ground.publish(
            xyz_to_pointcloud2(output.ground_points, msg.header, frame_id=out_frame)
        )
        self.pub_obstacles.publish(
            xyz_to_pointcloud2(output.obstacle_points, msg.header, frame_id=out_frame)
        )

        # Throttle OccupancyGrid publishing to publish_rate_hz.
        now_wall = time.monotonic()
        if (now_wall - self._last_map_pub_time) < self.publish_period:
            return
        self._last_map_pub_time = now_wall

        elev_cfg = self.pipeline.config.elevation
        trav_cfg = self.pipeline.config.traversability
        features = output.features
        stamp = msg.header.stamp

        self.pub_traversability.publish(
            array_to_occupancy_grid(
                features.traversability_cost,
                elev_cfg.resolution,
                elev_cfg.origin_x,
                elev_cfg.origin_y,
                stamp,
                out_frame,
            )
        )

        elev_grid = scalar_grid_to_cost(features.elevation, features.valid_mask)
        self.pub_elevation.publish(
            array_to_occupancy_grid(
                elev_grid, elev_cfg.resolution, elev_cfg.origin_x, elev_cfg.origin_y, stamp, out_frame
            )
        )

        slope_grid = scalar_grid_to_cost(
            features.slope_deg, features.valid_mask, vmin=0.0, vmax=trav_cfg.max_slope_deg
        )
        self.pub_slope.publish(
            array_to_occupancy_grid(
                slope_grid, elev_cfg.resolution, elev_cfg.origin_x, elev_cfg.origin_y, stamp, out_frame
            )
        )

        rough_grid = scalar_grid_to_cost(
            features.roughness_m, features.valid_mask, vmin=0.0, vmax=trav_cfg.max_roughness_m
        )
        self.pub_roughness.publish(
            array_to_occupancy_grid(
                rough_grid, elev_cfg.resolution, elev_cfg.origin_x, elev_cfg.origin_y, stamp, out_frame
            )
        )

        if self._scan_count == 1 or self._scan_count % 20 == 0:
            s = output.stats
            self.get_logger().info(
                f"Scan #{self._scan_count}: raw={s['raw']} -> filtered={s['after_voxel']} "
                f"(ground={s['ground']}, obs={s['obstacles']}) | "
                f"cells: safe={s['traversable']}, diff={s['difficult']}, "
                f"blocked={s['non_traversable']}"
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TerrainPerceptionNode()
    # Two threads: the cloud callback waits for TF, so TF must be received in parallel.
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():  # otherwise just Ctrl+C racing with the second thread
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
