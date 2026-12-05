#!/usr/bin/env python3
"""Offline checks for the dashboard helpers (no ROS needed).

    python3 scripts/test_dashboard_offline.py
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/drona_swarm'))
from drona_swarm.dashboard_core import (image_to_bgr, nearest_neighbours, odometry_summary,  # noqa: E402
                                        per_drone_collision, quaternion_to_euler)


def q(r, p, y):
    cr, sr = math.cos(r/2), math.sin(r/2)
    cp, sp = math.cos(p/2), math.sin(p/2)
    cy, sy = math.cos(y/2), math.sin(y/2)
    return (sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)


for rpy in [(0.1, -0.2, 2.5), (0, 0, -3), (0.3, 0.4, 0.0)]:
    got = quaternion_to_euler(*q(*rpy))
    assert all(abs(a-b) < 1e-9 for a, b in zip(got, rpy)), (rpy, got)

s = odometry_summary((1, 2, 3), q(0, 0, math.pi/2), (1, 0, 0), (0, 0, .5))
assert abs(s['v'][1]-1) < 1e-9 and abs(s['v'][0]) < 1e-9, 'body->world velocity rotation'

report = {'status': 'WARNING', 'pairs': [
    {'a': 'd1', 'b': 'd2', 'distance_m': .7, 'predicted_distance_m': .55, 'time_to_closest_s': .3, 'level': 'WARNING'},
    {'a': 'd1', 'b': 'd3', 'distance_m': 1., 'predicted_distance_m': 1., 'time_to_closest_s': 0., 'level': 'SAFE'},
    {'a': 'd3', 'b': 'd4', 'distance_m': .9, 'predicted_distance_m': .9, 'time_to_closest_s': 0., 'level': 'SAFE'},
    {'a': 'd2', 'b': 'd4', 'distance_m': .8, 'predicted_distance_m': .8, 'time_to_closest_s': 0., 'level': 'SAFE'}]}
per = per_drone_collision(report)
assert per['d1']['level'] == 'WARNING' and per['d1']['nearest'] == 'd2'
assert per['d3']['nearest'] == 'd4' and per['d4']['nearest'] == 'd2'
assert nearest_neighbours({'d1': (0, 0, 0), 'd2': (1, 0, 0), 'd3': (0, .5, 0)})['d1']['nearest'] == 'd3'

img = np.random.randint(0, 255, (4, 5, 3), np.uint8)
assert (image_to_bgr('rgb8', 5, 4, 15, img.tobytes()) == img[:, :, ::-1]).all()
padded = np.zeros((4, 16), np.uint8)
padded[:, :15] = img.reshape(4, 15)
assert (image_to_bgr('bgr8', 5, 4, 16, padded.tobytes()) == img).all(), 'row padding'
depth = np.linspace(.5, 5, 20, dtype=np.float32).reshape(4, 5)
depth[0, 0] = np.nan
assert image_to_bgr('32FC1', 5, 4, 20, depth.tobytes()).shape == (4, 5, 3)
print('dashboard offline checks: PASS')
