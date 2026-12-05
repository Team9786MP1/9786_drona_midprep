"""RViz2 markers, desired-vs-estimated tracks and CSV performance logging."""
import csv
import math
import os
from collections import deque
from pathlib import Path
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from drona_interfaces.msg import (SwarmState, SwarmReference,
                                  SafetyStatus, MissionStatus)
from .core import IDS, norm, sub
from .common import state_dict, reference_dict, age, now


class Monitor(Node):
    def __init__(self):
        super().__init__('swarm_monitor')
        self.estimate = self.reference = self.safety = self.mission = None
        self.trails = {d: deque(maxlen=180) for d in IDS}
        self.pub = self.create_publisher(MarkerArray, '/swarm/markers', 10)
        self.create_subscription(SwarmState, '/swarm/estimated_state',
                                 self.set_estimate, 10)
        self.create_subscription(SwarmReference, '/swarm/reference',
                                 self.set_reference, 10)
        self.create_subscription(SafetyStatus, '/swarm/safety_status',
                                 self.set_safety, 10)
        self.create_subscription(MissionStatus, '/swarm/mission_status',
                                 self.set_mission, 10)
        self.create_timer(0.10, self.update)
        base = Path(os.path.expanduser('~/.ros/drona_swarm'))
        base.mkdir(parents=True, exist_ok=True)
        self.csv_path = base / f'swarm_log_{int(now(self))}.csv'
        self.csv_file = self.csv_path.open('w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(['time', 'mission', 'phase', 'drone_id',
                                  'target_x', 'target_y', 'target_z',
                                  'estimated_x', 'estimated_y', 'estimated_z',
                                  'position_error_m', 'valid',
                                  'minimum_separation_m', 'safety_mode'])
        self.get_logger().info('Writing telemetry to %s' % self.csv_path)

    def set_estimate(self, msg):
        self.estimate = msg

    def set_reference(self, msg):
        self.reference = msg

    def set_safety(self, msg):
        self.safety = msg

    def set_mission(self, msg):
        self.mission = msg

    def marker(self, group, num, kind, pos, rgb, size=0.13):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = group
        m.id = num
        m.type = kind
        m.action = Marker.ADD
        m.pose.position = Point(x=float(pos[0]), y=float(pos[1]), z=float(pos[2]))
        m.pose.orientation.w = 1.0
        m.scale.x = size
        m.scale.y = size
        m.scale.z = size
        m.color.r, m.color.g, m.color.b = rgb
        m.color.a = 0.93
        m.lifetime.sec = 1
        return m

    def update(self):
        if (self.estimate is None or self.reference is None or
                age(self, self.estimate) > 0.25 or
                age(self, self.reference) > 0.25):
            return
        states = state_dict(self.estimate)
        targets = reference_dict(self.reference)
        if set(states) != set(IDS) or set(targets) != set(IDS):
            return
        palette = [(0.15, 0.50, 1.), (0.10, 0.75, 0.75),
                   (0.25, 0.80, 0.38), (0.80, 0.35, 1.)]
        arr = MarkerArray()
        safety_mode = self.safety.mode if self.safety else 'unknown'
        sep = self.safety.min_separation if self.safety else -1.0
        mission = self.mission.mission if self.mission else 'unknown'
        phase = self.mission.phase if self.mission else 'unknown'
        t = now(self)
        for i, d in enumerate(IDS):
            p = states[d]['p']
            q = targets[d]['p']
            if states[d]['valid']:
                self.trails[d].append(p)
            body = self.marker('actual', i, Marker.SPHERE, p,
                               palette[i % len(palette)] if states[d]['valid'] else (1, 0, 0), 0.17)
            target = self.marker('desired', i, Marker.SPHERE, q,
                                 (1.0, 0.68, 0.10), 0.095)
            target.color.a = 0.55
            arr.markers.extend((body, target))
            line = self.marker('error', i, Marker.LINE_STRIP, (0, 0, 0),
                               (0.80, 0.20, 0.75), 0.025)
            line.points = [Point(x=float(x), y=float(y), z=float(z))
                           for x, y, z in (p, q)]
            arr.markers.append(line)
            trail = self.marker('trails', i, Marker.LINE_STRIP, (0, 0, 0),
                                palette[i % len(palette)], 0.025)
            trail.points = [Point(x=float(x), y=float(y), z=float(z))
                            for x, y, z in self.trails[d]]
            arr.markers.append(trail)
            label = self.marker('labels', i, Marker.TEXT_VIEW_FACING,
                                (p[0], p[1], p[2] + 0.24), (1., 1., 1.), 0.16)
            label.text = d
            arr.markers.append(label)
            error = norm(sub(q, p)) if states[d]['valid'] else float('nan')
            self.csv_writer.writerow([f'{t:.3f}', mission, phase, d,
                                      *[f'{x:.5f}' for x in q],
                                      *[f'{x:.5f}' for x in p],
                                      f'{error:.5f}', int(states[d]['valid']),
                                      f'{sep:.5f}', safety_mode])
        # Desired formation connectivity, useful for visually auditing geometry.
        path = self.marker('formation_edges', 0, Marker.LINE_STRIP, (0, 0, 0),
                           (1.0, 0.70, 0.2), 0.02)
        indices = list(range(len(IDS))) + ([0] if mission in ('circle', 'circle_rotating_wave', 'circle_orbit') else [])
        path.points = [Point(x=float(targets[IDS[i]]['p'][0]),
                             y=float(targets[IDS[i]]['p'][1]),
                             z=float(targets[IDS[i]]['p'][2]))
                       for i in indices]
        arr.markers.append(path)
        self.csv_file.flush()
        self.pub.publish(arr)

    def destroy_node(self):
        if not self.csv_file.closed:
            self.csv_file.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
