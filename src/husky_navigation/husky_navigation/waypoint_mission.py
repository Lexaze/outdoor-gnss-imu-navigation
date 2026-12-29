#!/usr/bin/env python3
"""Drive a waypoint mission with Nav2 and evaluate it against ground truth (Tasks 3.8, 3.11).

    ros2 run husky_navigation waypoint_mission --ros-args -p mission:=course

Writes ``<name>.json``, ``<name>.csv`` (true path), ``<name>_estimate.csv`` and ``<name>.png`` to ``output_dir``.
"""

import csv
import json
import os
import sys

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile

from husky_navigation.metrics import (
    load_obstacles, quat_to_rpy, summarize_leg, summarize_mission)
from husky_navigation.missions import load_mission


class MissionRunner(BasicNavigator):
    """Sends goals one at a time and records true and estimated poses."""

    def __init__(self):
        super().__init__('waypoint_mission')
        self.set_parameters([Parameter('use_sim_time', value=True)])
        self.declare_parameter('mission', 'course')
        self.declare_parameter('output_dir', 'generated/navigation')
        self.declare_parameter('label', '')
        self.declare_parameter('goal_timeout', 180.0)
        self.truth, self.estimate, self.terrain = [], [], None
        self.create_subscription(
            Odometry, '/ground_truth/odom', lambda m: self._add(self.truth, m), 50)
        self.create_subscription(
            Odometry, '/odometry/filtered', lambda m: self._add(self.estimate, m), 50)
        self.create_subscription(
            OccupancyGrid, '/traversability_map', self._on_terrain,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on_terrain(self, msg):
        self.terrain = msg

    @staticmethod
    def _add(rows, msg):
        p, q, s = msg.pose.pose.position, msg.pose.pose.orientation, msg.header.stamp
        rows.append((s.sec + s.nanosec * 1e-9, p.x, p.y, p.z, *quat_to_rpy(q.x, q.y, q.z, q.w)))

    def wait_for_data(self, seconds=20.0):
        """Return False when ground truth or odometry never arrives."""
        for _ in range(int(seconds / 0.2)):
            if self.truth and self.estimate and self.terrain:
                return True
            rclpy.spin_once(self, timeout_sec=0.2)
        return False

    def drive_to(self, goal, timeout):
        """Drive to one ``(x, y, yaw)`` goal; returns ``True`` on success."""
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = goal[0], goal[1]
        pose.pose.orientation.z = float(np.sin(goal[2] / 2))
        pose.pose.orientation.w = float(np.cos(goal[2] / 2))
        if not self.goToPose(pose):
            return False
        start = self.truth[-1][0]
        while not self.isTaskComplete():
            if self.truth[-1][0] - start > timeout:
                self.warn('Goal timed out, cancelling')
                self.cancelTask()
                return False
        return self.getResult() == TaskResult.SUCCEEDED


def save_plot(path, title, truth, estimate, goals, obstacles, terrain):
    """Plot trajectories over the terrain cost map."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon

    fig, ax = plt.subplots(figsize=(8, 7))
    if terrain is not None:
        i = terrain.info
        grid = np.array(terrain.data, dtype=float).reshape(i.height, i.width)
        x0, y0 = i.origin.position.x, i.origin.position.y
        im = ax.imshow(
            np.ma.masked_less(grid, 0), origin='lower', cmap='Greys', vmin=0, vmax=130,
            extent=(x0, x0 + i.width * i.resolution, y0, y0 + i.height * i.resolution))
        fig.colorbar(im, ax=ax, label='Terrain cost (100 = blocked)', shrink=0.8)
    for o in obstacles:
        if o['r'] > 0:
            ax.add_patch(Circle((o['x'], o['y']), o['r'], fill=False, ec='tab:red'))
        else:
            c, k = np.cos(o['yaw']), np.sin(o['yaw'])
            corners = np.array([(1, 1), (-1, 1), (-1, -1), (1, -1)]) * (o['hx'], o['hy'])
            corners = corners @ np.array([[c, k], [-k, c]]) + (o['x'], o['y'])
            ax.add_patch(Polygon(corners, fill=False, ec='tab:red'))
    truth, estimate = np.array(truth), np.array(estimate)
    ax.plot(truth[:, 1], truth[:, 2], color='tab:blue', lw=2, label='True path')
    ax.plot(estimate[:, 1], estimate[:, 2], color='tab:orange', ls='--', label='Estimated path')
    for n, g in enumerate(goals, 1):
        ax.plot(g[0], g[1], 'o', color='tab:green', label='Waypoint' if n == 1 else None)
        ax.annotate(str(n), (g[0], g[1]), xytext=(6, 6), textcoords='offset points')
    ax.set(title=title, xlabel='x (m)', ylabel='y (m)', aspect='equal')
    ax.set_xlim(-14, 16)
    ax.set_ylim(-13, 13)
    ax.legend(loc='upper left')
    fig.savefig(path, dpi=130, bbox_inches='tight')
    plt.close(fig)


def main(args=None):
    """Run the mission named by the ``mission`` parameter (a name or a YAML path)."""
    rclpy.init(args=args)
    node = MissionRunner()
    path = node.get_parameter('mission').value
    if not path.endswith('.yaml'):
        path = os.path.join(
            get_package_share_directory('husky_navigation'), 'missions', path + '.yaml')
    mission = load_mission(path)
    world = os.path.join(
        get_package_share_directory('terrain_perception'), 'worlds', 'rough_terrain.sdf')
    obstacles = load_obstacles(world)
    timeout = node.get_parameter('goal_timeout').value

    legs = []
    try:
        node.waitUntilNav2Active(localizer='controller_server')
        if not node.wait_for_data():
            node.error('No /ground_truth/odom, /odometry/filtered or /traversability_map')
            return 2
        first_truth, first_est = len(node.truth) - 1, len(node.estimate) - 1
        for i, goal in enumerate(mission.goals, 1):
            node.info(f'Waypoint {i}/{len(mission.goals)}: ({goal[0]:.2f}, {goal[1]:.2f})')
            begin, ok = len(node.truth) - 1, False
            try:
                ok = node.drive_to(goal, timeout)
                for _ in range(10):  # collect the final resting pose
                    rclpy.spin_once(node, timeout_sec=0.05)
            finally:  # an interrupted leg is still reported, as failed
                leg = summarize_leg(np.array(node.truth[begin:]), goal, obstacles, ok)
                t, e = node.truth[-1], node.estimate[-1]
                leg['localization_error_m'] = float(np.hypot(t[1] - e[1], t[2] - e[2]))
                legs.append(leg)
                print(', '.join(
                    f'{k}={v:.2f}' if isinstance(v, float) else f'{k}={v}'
                    for k, v in leg.items()), flush=True)
    except (KeyboardInterrupt, ExternalShutdownException):
        if rclpy.ok():
            node.cancelTask()

    if legs:
        out = node.get_parameter('output_dir').value
        os.makedirs(out, exist_ok=True)
        label = node.get_parameter('label').value
        name = f'{mission.name}_{label}' if label else mission.name
        summary = summarize_mission(legs, len(mission.goals))
        truth, estimate = node.truth[first_truth:], node.estimate[first_est:]
        with open(os.path.join(out, name + '.json'), 'w') as f:
            json.dump({'mission': name, 'summary': summary, 'legs': legs}, f, indent=2)
        for suffix, rows in (('', truth), ('_estimate', estimate)):
            with open(os.path.join(out, f'{name}{suffix}.csv'), 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['t', 'x', 'y', 'z', 'roll', 'pitch', 'yaw'])
                writer.writerows(rows)
        save_plot(os.path.join(out, name + '.png'), name, truth, estimate,
                  mission.goals, obstacles, node.terrain)
        print(f'Results saved to {os.path.abspath(out)}/{name}.*')
        print(json.dumps(summary), flush=True)
    node.destroy_node()
    rclpy.try_shutdown()
    done = sum(leg['succeeded'] for leg in legs)
    return 0 if done == len(mission.goals) else 1


if __name__ == '__main__':
    sys.exit(main())
