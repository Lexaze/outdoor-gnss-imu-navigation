"""Mission files: waypoints in the map frame or as latitude/longitude (Task 3.8)."""

from dataclasses import dataclass, field
import math
from typing import List, Optional, Tuple

import yaml

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


@dataclass
class Mission:
    """Ordered ``(x, y, yaw)`` goals in the map frame."""

    name: str
    goals: List[Tuple[float, float, float]] = field(default_factory=list)


def _radii(lat_deg: float) -> Tuple[float, float]:
    """Return metres per radian of latitude and longitude at ``lat_deg``."""
    lat = math.radians(lat_deg)
    w = math.sqrt(1.0 - WGS84_E2 * math.sin(lat) ** 2)
    return WGS84_A * (1.0 - WGS84_E2) / w ** 3, WGS84_A / w * math.cos(lat)


def latlon_to_enu(lat: float, lon: float, lat0: float, lon0: float) -> Tuple[float, float]:
    """Project to local east/north metres around the datum (accurate to cm within ~1 km)."""
    north, east = _radii(lat0)
    return math.radians(lon - lon0) * east, math.radians(lat - lat0) * north


def enu_to_latlon(x: float, y: float, lat0: float, lon0: float) -> Tuple[float, float]:
    """Inverse of :func:`latlon_to_enu`."""
    north, east = _radii(lat0)
    return lat0 + math.degrees(y / north), lon0 + math.degrees(x / east)


def parse_mission(data: dict) -> Mission:
    """Build a :class:`Mission`; a waypoint without ``yaw`` faces the next waypoint."""
    frame = data.get('frame', 'map')
    waypoints = data.get('waypoints') or []
    if not waypoints:
        raise ValueError('mission has no waypoints')

    if frame == 'map':
        points = [(float(w['x']), float(w['y'])) for w in waypoints]
    elif frame == 'gps':
        if 'datum' not in data:
            raise ValueError("a 'gps' mission needs a datum (lat, lon of the map origin)")
        lat0, lon0 = float(data['datum']['lat']), float(data['datum']['lon'])
        points = [latlon_to_enu(float(w['lat']), float(w['lon']), lat0, lon0) for w in waypoints]
    else:
        raise ValueError(f"unknown mission frame '{frame}' (use 'map' or 'gps')")

    goals = []
    for i, (x, y) in enumerate(points):
        yaw: Optional[float] = waypoints[i].get('yaw')
        if yaw is None:
            if i + 1 < len(points):
                yaw = math.atan2(points[i + 1][1] - y, points[i + 1][0] - x)
            elif i > 0:
                yaw = goals[-1][2]
            else:
                yaw = math.atan2(y, x)
        goals.append((x, y, float(yaw)))
    return Mission(str(data.get('name', 'mission')), goals)


def load_mission(path: str) -> Mission:
    """Read a mission YAML file."""
    with open(path) as f:
        return parse_mission(yaml.safe_load(f))
