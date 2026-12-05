"""ID-based camera-to-world localization, smoothing and stale-data checks."""
import rclpy
from rclpy.node import Node
from drona_interfaces.msg import SwarmState
from .core import IDS, camera_to_world, add, sub, scale
from .camera import CAMERA_ORIGIN, CAMERA_YAW
from .common import now, age, state_dict, new_state


class Localization(Node):
    def __init__(self):
        super().__init__('swarm_localization')
        self.position = {}
        self.velocity = {}
        self.last_seen = {}
        self.pub = self.create_publisher(SwarmState, '/swarm/estimated_state', 10)
        self.create_subscription(SwarmState, '/vision/camera_detections',
                                 self.update_measurement, 10)
        self.create_timer(0.02, self.publish)

    def update_measurement(self, msg):
        if msg.header.frame_id != 'camera' or age(self, msg) > 0.3:
            return
        sample_time = now(self)
        for d, sample in state_dict(msg).items():
            if d not in IDS or not sample['valid']:
                continue
            p = camera_to_world(sample['p'], CAMERA_ORIGIN, CAMERA_YAW)
            if d not in self.position:
                self.position[d], self.velocity[d] = p, (0., 0., 0.)
            else:
                dt = max(0.01, sample_time - self.last_seen[d])
                previous = self.position[d]
                # Exponential smoothing; velocity inferred from filtered poses.
                next_p = add(scale(previous, 0.30), scale(p, 0.70))
                raw_velocity = scale(sub(next_p, previous), 1.0 / dt)
                self.velocity[d] = add(scale(self.velocity[d], 0.55),
                                       scale(raw_velocity, 0.45))
                self.position[d] = next_p
            self.last_seen[d] = sample_time

    def publish(self):
        data = {}
        t = now(self)
        for d in IDS:
            valid = d in self.last_seen and (t - self.last_seen[d] <= 0.32)
            data[d] = {
                'p': self.position.get(d, (0., 0., 0.)),
                'v': self.velocity.get(d, (0., 0., 0.)),
                'valid': valid,
                'confidence': 1.0 if valid else 0.0,
            }
        self.pub.publish(new_state(self, data))


def main():
    rclpy.init()
    node = Localization()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
