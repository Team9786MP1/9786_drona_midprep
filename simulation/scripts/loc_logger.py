#!/usr/bin/env python3
"""Record ground truth and camera-estimated drone positions to one CSV.

Run in a sourced terminal while the Gazebo simulation is running:

    python3 loc_logger.py ~/drona_logs/localization.csv

Stop with Ctrl+C. Each row is one drone in one message:
    recv_time   simulation time when the message arrived (s)
    stamp       time stamp inside the message (s); for the camera estimate
                this is the time the frame was taken
    source      truth (/sim/truth) or camera (/swarm/estimated_state)
    drone, x, y, z, valid, confidence, phase (mission phase at that moment)
    architecture  central or hybrid (hybrid once drone agents are heard on
                /swarm/peer_state). Both architectures localize the same
                way: every drone uses its own entry of /swarm/estimated_state.

Works for both architectures of this workspace:
    ros2 launch drona_swarm gazebo.launch.py architecture:=central ...
    ros2 launch drona_swarm gazebo.launch.py architecture:=hybrid ...
"""
import csv
import sys
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from drona_interfaces.msg import SwarmState, MissionStatus, PeerState
from rclpy.qos import qos_profile_sensor_data


class LocLogger(Node):
    def __init__(self, path):
        super().__init__('loc_logger', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        Path(path).expanduser().parent.mkdir(parents=True, exist_ok=True)
        self.file = open(Path(path).expanduser(), 'w', newline='')
        self.out = csv.writer(self.file)
        self.out.writerow(['recv_time', 'stamp', 'source', 'drone', 'x', 'y', 'z', 'valid', 'confidence', 'phase', 'architecture'])
        self.phase = ''
        self.arch = 'central'
        self.rows = 0
        self.create_subscription(SwarmState, '/sim/truth', lambda m: self.write(m, 'truth'), 50)
        self.create_subscription(SwarmState, '/swarm/estimated_state', lambda m: self.write(m, 'camera'), 50)
        self.create_subscription(MissionStatus, '/swarm/mission_status', self.on_phase, 10)
        self.create_subscription(PeerState, '/swarm/peer_state', self.on_peer, qos_profile_sensor_data)
        self.create_timer(5.0, self.report)
        self.get_logger().info(f'writing {path}')

    def on_phase(self, msg):
        self.phase = msg.phase

    def on_peer(self, msg):
        self.arch = 'hybrid'

    def write(self, msg, source):
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        for d in msg.drones:
            p = d.position
            self.out.writerow([f'{now:.4f}', f'{stamp:.4f}', source, d.drone_id,
                               f'{p.x:.4f}', f'{p.y:.4f}', f'{p.z:.4f}', int(d.valid), f'{d.confidence:.3f}', self.phase, self.arch])
            self.rows += 1

    def report(self):
        self.file.flush()
        self.get_logger().info(f'{self.rows} rows, {self.arch}, phase "{self.phase}"')


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else '~/drona_logs/localization.csv'
    rclpy.init()
    node = LocLogger(path)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.file.close()
        print(f'saved {node.rows} rows to {path}')


if __name__ == '__main__':
    main()
