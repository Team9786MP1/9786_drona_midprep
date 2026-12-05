"""Four-agent 3-D acceleration-limited dynamics with drag, wind and latency.

This is a point-mass simulation, NOT a rotor/attitude or Gazebo physics model.
It is suitable for end-to-end ROS 2 architecture and controller validation.
"""
import math
import random
import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool
from drona_interfaces.msg import SwarmState, SwarmCommand
from .core import IDS, formation, add, sub, scale, clamp_norm
from .common import new_state, command_dict, age, now


class Plant(Node):
    def __init__(self):
        super().__init__('swarm_plant')
        self.declare_parameter('wind_enabled', True)
        self.declare_parameter('step_sec', 0.02)
        self.dt = float(self.get_parameter('step_sec').value)
        self.wind_enabled = bool(self.get_parameter('wind_enabled').value)
        self.rng = random.Random(104)
        self.p = dict(zip(IDS, formation('line', altitude=0.72)))
        self.v = {d: (0., 0., 0.) for d in IDS}
        self.cmd = {d: (0., 0., 0.) for d in IDS}
        self.last_command_time = -1e9
        self.start = now(self)
        self.pub = self.create_publisher(SwarmState, '/sim/truth', 10)
        self.create_subscription(SwarmCommand, '/swarm/safe_command',
                                 self.on_command, 10)
        self.create_service(SetBool, '/sim/set_wind', self.toggle_wind)
        self.create_timer(self.dt, self.update)

    def toggle_wind(self, request, response):
        self.wind_enabled = bool(request.data)
        response.success = True
        response.message = f'wind_enabled={self.wind_enabled}'
        return response

    def on_command(self, msg):
        if age(self, msg) > 0.3:
            return
        entries = command_dict(msg)
        if set(entries) == set(IDS):
            self.cmd = entries
            self.last_command_time = now(self)

    def update(self):
        t = now(self) - self.start
        active = (now(self) - self.last_command_time) < 0.25
        for i, drone_id in enumerate(IDS):
            vset = self.cmd[drone_id] if active else (0., 0., 0.)
            # First-order velocity servo with bounded acceleration.
            acceleration = scale(sub(vset, self.v[drone_id]), 1.0 / 0.38)
            if self.wind_enabled:
                wind = (0.11*math.sin(0.65*t + i*0.4),
                        0.07*math.cos(0.41*t + i*0.7),
                        0.04*math.sin(0.52*t + i))
                acceleration = add(acceleration, wind)
            acceleration = add(acceleration, tuple(self.rng.gauss(0, 0.012)
                                                   for _ in range(3)))
            acceleration = clamp_norm(acceleration, 1.7)
            v = clamp_norm(add(self.v[drone_id], scale(acceleration, self.dt)),
                           1.2)
            p = add(self.p[drone_id], scale(v, self.dt))
            # Arena envelope acts as the simulation world's hard boundary.
            limits = [(-3.0, 3.0), (-3.0, 3.0), (0.0, 2.5)]
            p = tuple(max(lo, min(hi, x)) for x, (lo, hi) in zip(p, limits))
            v = tuple(0. if p[j] in limits[j] else v[j] for j in range(3))
            self.p[drone_id], self.v[drone_id] = p, v
        self.pub.publish(new_state(self, {d: {'p': self.p[d], 'v': self.v[d]}
                                          for d in IDS}))


def main():
    rclpy.init()
    node = Plant()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
