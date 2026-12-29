"""Navigation metrics from ground-truth poses (Task 3.11). No ROS dependencies."""

import math
from typing import Dict, List, Sequence, Tuple
import xml.etree.ElementTree as ET

import numpy as np

HALF_LENGTH, HALF_WIDTH = 0.495, 0.335
MIN_OBSTACLE_HEIGHT = 0.5  # lower shapes (rocks, ledge) are terrain, covered by the tilt metric


def quat_to_rpy(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    """Convert a quaternion to roll, pitch, yaw."""
    return (
        math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
        math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    )


def load_obstacles(sdf_path: str) -> List[Dict[str, float]]:
    """Return the upright ``obstacle_*`` boxes and cylinders of the world file."""
    obstacles = []
    for model in ET.parse(sdf_path).getroot().iter('model'):
        if not model.get('name', '').startswith('obstacle_'):
            continue
        pose = [float(v) for v in model.findtext('pose', '0 0 0 0 0 0').split()]
        geometry = model.find('.//collision/geometry')
        box, cyl = geometry.find('box'), geometry.find('cylinder')
        obs = {'name': model.get('name'), 'x': pose[0], 'y': pose[1], 'yaw': pose[5]}
        if box is not None:
            sx, sy, sz = (float(v) for v in box.findtext('size').split())
            obs.update(hx=sx / 2, hy=sy / 2, r=0.0)
        elif cyl is not None:
            sz = float(cyl.findtext('length'))
            obs.update(hx=0.0, hy=0.0, r=float(cyl.findtext('radius')))
        else:
            continue
        if sz >= MIN_OBSTACLE_HEIGHT:
            obstacles.append(obs)
    return obstacles


def _footprint(n: int = 12) -> np.ndarray:
    t = np.linspace(-1, 1, n)
    o = np.ones(n)
    return np.concatenate([
        np.stack([t * HALF_LENGTH, s * o * HALF_WIDTH], 1) for s in (-1, 1)
    ] + [
        np.stack([s * o * HALF_LENGTH, t * HALF_WIDTH], 1) for s in (-1, 1)
    ])


def clearance(x: float, y: float, yaw: float, obstacles: Sequence[dict]) -> float:
    """Smallest distance (m) between the robot outline and any obstacle; 0 when touching."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = _footprint() @ np.array([[c, s], [-s, c]]) + (x, y)
    best = math.inf
    for o in obstacles:
        c, s = math.cos(o['yaw']), math.sin(o['yaw'])
        local = (pts - (o['x'], o['y'])) @ np.array([[c, -s], [s, c]])
        d = np.maximum(np.abs(local) - (o['hx'], o['hy']), 0.0)
        best = min(best, float(np.min(np.hypot(d[:, 0], d[:, 1]))) - o['r'])
    return max(best, 0.0)


def summarize_leg(
    truth: np.ndarray, goal: Sequence[float], obstacles: Sequence[dict], succeeded: bool
) -> Dict[str, float]:
    """Compute metrics for one waypoint from rows of ``t, x, y, z, roll, pitch, yaw``."""
    truth = np.asarray(truth, dtype=float)
    if truth.ndim != 2 or len(truth) < 2:
        raise ValueError('need at least two ground-truth samples')
    xy = truth[:, 1:3]
    length = float(np.sum(np.hypot(*np.diff(xy, axis=0).T)))
    straight = float(np.hypot(*(np.asarray(goal[:2]) - xy[0])))
    gap = min(clearance(r[1], r[2], r[6], obstacles) for r in truth) if obstacles else math.inf
    return {
        'succeeded': bool(succeeded),
        'time_s': float(truth[-1, 0] - truth[0, 0]),
        'path_length_m': length,
        'straight_line_m': straight,
        'goal_error_m': float(np.hypot(*(np.asarray(goal[:2]) - xy[-1]))),
        'min_clearance_m': gap,
        'max_tilt_deg': float(np.degrees(np.max(np.abs(truth[:, 4:6])))),
    }


def summarize_mission(legs: Sequence[dict], planned: int) -> Dict[str, float]:
    """Aggregate leg metrics; waypoints never attempted count as failures."""
    ok = [leg for leg in legs if leg['succeeded']]
    return {
        'waypoints': planned,
        'success_rate': len(ok) / planned,
        'mean_goal_error_m': float(np.mean([g['goal_error_m'] for g in ok])) if ok else None,
        'total_time_s': sum(g['time_s'] for g in legs),
        'total_path_m': sum(g['path_length_m'] for g in legs),
        'min_clearance_m': min(g['min_clearance_m'] for g in legs) if legs else None,
        'max_tilt_deg': max(g['max_tilt_deg'] for g in legs) if legs else None,
    }
