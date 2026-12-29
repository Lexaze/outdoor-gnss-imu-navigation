"""Unit tests for mission parsing and GPS conversion."""

import glob
import math
import os

import pytest

from husky_navigation.missions import enu_to_latlon, latlon_to_enu, load_mission, parse_mission

MISSIONS = os.path.join(os.path.dirname(__file__), '..', 'missions')


def test_latlon_round_trip():
    lat, lon = enu_to_latlon(120.0, -45.0, 9.04, 38.763)
    x, y = latlon_to_enu(lat, lon, 9.04, 38.763)
    assert (x, y) == pytest.approx((120.0, -45.0), abs=1e-6)


def test_one_arcminute_of_latitude_is_about_a_nautical_mile():
    _, y = latlon_to_enu(9.0 + 1 / 60, 38.0, 9.0, 38.0)
    assert y == pytest.approx(1843.1, abs=1.5)  # WGS84 value near the equator


def test_waypoints_face_the_next_one():
    m = parse_mission({'waypoints': [{'x': 0, 'y': 0}, {'x': 0, 'y': 2}, {'x': 2, 'y': 2}]})
    assert [g[2] for g in m.goals] == pytest.approx([math.pi / 2, 0.0, 0.0])


def test_explicit_yaw_is_kept():
    assert parse_mission({'waypoints': [{'x': 1, 'y': 1, 'yaw': 0.0}]}).goals[0][2] == 0.0


@pytest.mark.parametrize('bad', [
    {'waypoints': []},
    {'frame': 'gps', 'waypoints': [{'lat': 9, 'lon': 38}]},
    {'frame': 'utm', 'waypoints': [{'x': 1, 'y': 1}]},
])
def test_invalid_missions_are_rejected(bad):
    with pytest.raises(ValueError):
        parse_mission(bad)


def test_shipped_missions_load():
    files = glob.glob(os.path.join(MISSIONS, '*.yaml'))
    assert len(files) >= 3
    for f in files:
        assert load_mission(f).goals


def test_gps_demo_matches_its_map_comments():
    goals = load_mission(os.path.join(MISSIONS, 'gps_demo.yaml')).goals
    assert goals[0][:2] == pytest.approx((7.0, 0.3), abs=0.05)
    assert goals[1][:2] == pytest.approx((-2.0, -3.0), abs=0.05)
