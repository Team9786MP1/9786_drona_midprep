"""Synthetic external camera with calibrated transform, jitter and dropout."""
import random
import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool
from drona_interfaces.msg import SwarmState
from .core import IDS, world_to_camera
from .common import now, age, new_state, state_dict

CAMERA_ORIGIN = (0.35, -0.55, 2.8)
CAMERA_YAW = 0.24


class Camera(Node):
    def __init__(self):
        super().__init__('synthetic_camera')
        self.declare_parameter('noise_sigma', 0.012)
        self.declare_parameter('drop_probability', 0.015)
        self.sigma = float(self.get_parameter('noise_sigma').value)
        self.drop_probability = float(self.get_parameter('drop_probability').value)
        self.forced_dropout = False
        self.rng = random.Random(1007)
        self.truth = None
        self.pub = self.create_publisher(SwarmState, '/vision/camera_detections', 10)
        self.create_subscription(SwarmState, '/sim/truth', self.read_truth, 10)
        self.create_service(SetBool, '/sim/set_vision_dropout', self.toggle)
        self.create_timer(0.04, self.update)

    def toggle(self, request, response):
        self.forced_dropout = bool(request.data)
        response.success = True
        response.message = f'forced_dropout={self.forced_dropout}'
        return response

    def read_truth(self, msg):
        self.truth = msg

    def update(self):
        if self.truth is None or age(self, self.truth) > 0.2:
            return
        source = state_dict(self.truth)
        data = {}
        for drone_id in IDS:
            p = world_to_camera(source[drone_id]['p'], CAMERA_ORIGIN, CAMERA_YAW)
            measured = tuple(x + self.rng.gauss(0.0, self.sigma) for x in p)
            valid = source[drone_id]['valid'] and not self.forced_dropout and (
                self.rng.random() >= self.drop_probability)
            data[drone_id] = {'p': measured, 'v': (0., 0., 0.),
                              'valid': valid,
                              'confidence': 1.0 if valid else 0.0}
        self.pub.publish(new_state(self, data, frame='camera'))


def main():
    rclpy.init()
    node = Camera()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
