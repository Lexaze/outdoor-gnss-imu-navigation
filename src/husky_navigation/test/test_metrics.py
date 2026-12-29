"""Unit tests for the navigation metrics."""

import math
import os

import numpy as np
import pytest

from husky_navigation.metrics import (
    clearance, load_obstacles, quat_to_rpy, summarize_leg, summarize_mission)

WORLD = os.path.join(
    os.path.dirname(__file__), '..', '..', 'terrain_perception', 'worlds', 'rough_terrain.sdf')
BOX = {'x': 5.0, 'y': 0.0, 'yaw': 0.0, 'hx': 0.5, 'hy': 0.5, 'r': 0.0}


def test_clearance_to_box_depends_on_heading():
    assert clearance(3.0, 0.0, 0.0, [BOX]) == pytest.approx(5 - 0.5 - 3 - 0.495, abs=1e-6)
    assert clearance(3.0, 0.0, math.pi / 2, [BOX]) == pytest.approx(5 - 0.5 - 3 - 0.335, abs=1e-6)


def test_clearance_to_rotated_box():
    # A box turned by 45 deg points a corner at the robot.
    turned = dict(BOX, yaw=math.pi / 4)
    assert clearance(3.0, 0.0, 0.0, [turned]) == pytest.approx(
        5 - math.sqrt(0.5) - 3 - 0.495, abs=0.05)


def test_clearance_to_cylinder_and_contact():
    cyl = {'x': 0.0, 'y': 3.0, 'yaw': 0.0, 'hx': 0.0, 'hy': 0.0, 'r': 1.0}
    assert clearance(0.0, 0.0, 0.0, [cyl]) == pytest.approx(3 - 1 - 0.335, abs=0.01)
    assert clearance(0.0, 2.0, 0.0, [cyl]) == 0.0


def test_quat_to_rpy_yaw():
    assert quat_to_rpy(0, 0, math.sin(0.4), math.cos(0.4)) == pytest.approx((0, 0, 0.8))


def test_leg_and_mission_summary():
    t = np.linspace(0, 10, 11)
    rows = np.stack([t, 0.5 * t, 0 * t, 0 * t, 0 * t, 0 * t + 0.1, 0 * t], 1)
    leg = summarize_leg(rows, (5.2, 0.0), [], True)
    assert leg['path_length_m'] == pytest.approx(5.0)
    assert leg['goal_error_m'] == pytest.approx(0.2)
    assert leg['time_s'] == pytest.approx(10.0)
    assert leg['max_tilt_deg'] == pytest.approx(math.degrees(0.1))
    summary = summarize_mission([leg, dict(leg, succeeded=False, goal_error_m=4.0)], planned=4)
    assert summary['success_rate'] == 0.25  # two waypoints were never attempted
    assert summary['mean_goal_error_m'] == pytest.approx(0.2)


def test_world_obstacles_are_found():
    names = {o['name'] for o in load_obstacles(WORLD)}
    assert names == {'obstacle_front', 'obstacle_left', 'obstacle_right'}
