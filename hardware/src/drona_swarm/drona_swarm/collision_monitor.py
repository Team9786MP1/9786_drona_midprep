"""ROS-time diagnostics for measured pairwise collision risk.

The monitor observes only the authoritative estimated state. Its constant-
velocity projection and the supervisor's zero-velocity HOLD do not guarantee
physical collision avoidance under inertia, latency, or estimation error.
"""
import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from drona_interfaces.msg import SwarmState

from .common import state_dict
from .core import IDS
from .safety_math import collision_report, validate_collision_parameters


class CollisionMonitor(Node):
    def __init__(self):
        super().__init__('swarm_collision_monitor')
        defaults = {'critical_distance': .50, 'warning_distance': .56,
                    'safe_distance': .65, 'prediction_horizon': .65,
                    'state_timeout': .20, 'publish_rate': 20.}
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.critical = float(self.get_parameter('critical_distance').value)
        self.warning = float(self.get_parameter('warning_distance').value)
        self.safe = float(self.get_parameter('safe_distance').value)
        self.horizon = float(self.get_parameter('prediction_horizon').value)
        self.timeout = float(self.get_parameter('state_timeout').value)
        rate = float(self.get_parameter('publish_rate').value)
        validate_collision_parameters(critical=self.critical, warning=self.warning,
                                      safe=self.safe, horizon=self.horizon, timeout=self.timeout)
        if not math.isfinite(rate) or rate <= 0:
            raise ValueError('Collision monitor publish_rate must be positive and finite')
        self.state = None
        self.pub = self.create_publisher(String, '/swarm/collision_status', 10)
        self.create_subscription(SwarmState, '/swarm/estimated_state', self.on_state, 10)
        self.create_timer(1. / rate, self.update)

    def on_state(self, msg):
        self.state = msg

    def update(self):
        now_ns = self.get_clock().now().nanoseconds
        stamp = now_ns * 1e-9
        states = {}
        state_age = float('nan')
        if self.state is not None and self.count_publishers('/swarm/estimated_state') <= 1:
            try:
                ids = [entry.drone_id for entry in self.state.drones]
                # Dictionary conversion alone would silently overwrite duplicate IDs.
                if len(ids) == len(IDS) and set(ids) == set(IDS):
                    source_stamp = self.state.header.stamp
                    if not 0 <= source_stamp.nanosec < 1_000_000_000:
                        raise ValueError('Invalid state timestamp')
                    states = state_dict(self.state)
                    # Subtract integer nanoseconds first, avoiding float rounding
                    # around the inclusive 0.20-second freshness boundary.
                    state_age = (now_ns - (source_stamp.sec * 1_000_000_000 +
                                           source_stamp.nanosec)) / 1_000_000_000
            except (AttributeError, TypeError, ValueError, OverflowError):
                pass
        report = collision_report(states, stamp=stamp, state_age=state_age,
                                  critical=self.critical, warning=self.warning,
                                  safe=self.safe, horizon=self.horizon, timeout=self.timeout)
        msg = String()
        msg.data = json.dumps(report, allow_nan=False, separators=(',', ':'))
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = CollisionMonitor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
