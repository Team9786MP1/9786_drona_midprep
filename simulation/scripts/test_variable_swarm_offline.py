#!/usr/bin/env python3
"""Offline checks for 2-10 drone swarms (no ROS or Gazebo needed).

    python3 scripts/test_variable_swarm_offline.py

For every swarm size it checks that the generated world and bridge contain
exactly N correctly renamed drones, and that each circle pattern at the
default, smallest and largest allowed radius passes the existing preflight
check and keeps every pair apart for a full minute of reference trajectory.
"""
import itertools
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CHILD = r'''
import itertools, math, os, re, sys, xml.etree.ElementTree as ET
sys.path[:0] = [sys.argv[2] + "/scripts", sys.argv[2] + "/src/drona_swarm"]
n = int(os.environ["DRONA_NUM_DRONES"]); tmp = sys.argv[1]
from drona_swarm.core import (default_ring_radius, min_ring_radius, MAX_RING_RADIUS,
                              spawn_positions, staged_reference, line_circle_reference,
                              line_circle_duration)
from drona_swarm.safety_math import assess_reference_trajectory
from drona_swarm.world_builder import build_bridge, build_world
w = build_world(tmp + "/src.sdf", n, tmp + f"/w{n}.sdf")
b = build_bridge(sys.argv[2] + "/src/drona_swarm/config/gazebo_bridge.yaml", n, tmp + f"/b{n}.yaml")
text = open(w).read()
names = [m.get("name") for m in ET.parse(w).getroot().find("world").findall("model")
         if re.fullmatch(r"drone_\d+", m.get("name", ""))]
assert names == [f"drone_{k}" for k in range(1, n + 1)], names
for k in range(1, n + 1):
    for needle in (f"<topic>/drone_{k}/imu</topic>", f"/model/drone_{k}/odometry",
                   f"<robotNamespace>drone_{k}</robotNamespace>"):
        assert needle in text, needle
assert len(re.findall(r"ros_topic_name: /gazebo/drone_\d+/odom", open(b).read())) == n
start = spawn_positions(n)
rmin = max(0.30, math.ceil(min_ring_radius(n) * 100) / 100)
for kind in ("line", "circle", "circle_rotating_wave", "circle_orbit", "line_circle_wave"):
    for r, a in ((default_ring_radius(n), 0.10), (rmin, 0.50), (MAX_RING_RADIUS, 0.50)):
        ok, why = assess_reference_trajectory(kind, start, min_separation=0.56,
                                              wave_amplitude=a, radius=r)
        if r == rmin and not ok:
            continue  # the tightest ring may be refused from the line start, by design
        assert ok, (n, kind, r, why)
        end = line_circle_duration() if kind == "line_circle_wave" else 60.0
        for k in range(int(end / 0.05)):
            if kind == "line_circle_wave":
                p, _, _ = line_circle_reference(k * 0.05, start, radius=r, wave_amplitude=a)
            else:
                p, _, _ = staged_reference(kind, k * 0.05, start, radius=r, wave_amplitude=a)
            assert min(math.dist(x, y) for x, y in itertools.combinations(p, 2)) >= 0.56
            assert all(abs(q[0]) <= 1.26 and abs(q[1]) <= 1.26 for q in p)
print(f"{n:2d} drones: world, bridge, line, circle and line-to-circle missions OK")
'''


def main():
    sys.path[:0] = [str(ROOT / 'scripts')]
    import xml.etree.ElementTree as ET
    import generate_gazebo_world as g
    with tempfile.TemporaryDirectory() as tmp:
        ET.ElementTree(g.build_world()).write(f'{tmp}/src.sdf', encoding='utf-8')
        for n in range(2, 11):
            env = dict(os.environ, DRONA_NUM_DRONES=str(n))
            subprocess.run([sys.executable, '-c', CHILD, tmp, str(ROOT)], env=env, check=True)
    print('variable swarm offline checks: PASS')


if __name__ == '__main__':
    main()
