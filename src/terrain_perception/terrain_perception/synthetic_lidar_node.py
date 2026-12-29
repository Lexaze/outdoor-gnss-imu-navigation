#!/usr/bin/env python3
"""Standalone synthetic 3D LiDAR publisher for Docker-free testing and RViz demos.

Publishes either the ``dev`` or ``unseen`` outdoor rough-terrain scene as
``sensor_msgs/msg/PointCloud2`` on ``/points`` so ``terrain_perception_node``
can be demonstrated and tuned immediately without waiting on Gazebo or teammates.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header

from terrain_perception.cloud_utils import xyz_to_pointcloud2
from terrain_perception.synthetic_terrain import (
    generate_dev_terrain,
    generate_unseen_terrain,
)


class SyntheticLidarNode(Node):
    """Publishes synthetic 3D LiDAR scans at a fixed rate."""

    def __init__(self):
        super().__init__('synthetic_lidar_node')
        self.declare_parameter('output_topic', '/points')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('scenario', 'dev')
        self.declare_parameter('publish_rate_hz', 2.0)

        topic = str(self.get_parameter('output_topic').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.scenario = str(self.get_parameter('scenario').value).lower()
        rate = max(float(self.get_parameter('publish_rate_hz').value), 0.1)

        if self.scenario == 'unseen':
            self.points, _ = generate_unseen_terrain()
        else:
            self.points, _ = generate_dev_terrain()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.pub = self.create_publisher(PointCloud2, topic, qos)
        self.timer = self.create_timer(1.0 / rate, self._publish_scan)

        self.get_logger().info(
            f"synthetic_lidar_node publishing scenario='{self.scenario}' "
            f'({self.points.shape[0]} pts) on {topic} in frame {self.frame_id}'
        )

    def _publish_scan(self) -> None:
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.frame_id
        msg = xyz_to_pointcloud2(self.points, header, frame_id=self.frame_id)
        self.pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SyntheticLidarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
