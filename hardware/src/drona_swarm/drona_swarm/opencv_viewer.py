"""Independent OpenCV display for annotated camera images and swarm status.

This node only subscribes: it cannot affect flight or the vision pipeline. The
camera state displayed beside a frame must carry that frame's capture stamp.
"""
from collections import deque
import json
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
from std_msgs.msg import String
from drona_interfaces.msg import SwarmState


IDS = ('d1', 'd2', 'd3', 'd4')
WINDOW = 'Drona Swarm - Camera and Status'
DEPTH_WINDOW = 'Drona Swarm - Depth'
IMAGE_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=2,
                       reliability=ReliabilityPolicy.BEST_EFFORT)


def _number(value):
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (TypeError, ValueError, OverflowError):
        return None


def _stamp(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _fresh(now, then, limit):
    now, then = _number(now), _number(then)
    return now is not None and then is not None and 0. <= now - then <= limit


def _vector(value):
    try:
        if len(value) != 3:
            return None
        values = tuple(_number(item) for item in value)
        return values if all(item is not None for item in values) else None
    except (TypeError, ValueError):
        return None


class ViewerModel:
    """Small display-only cache; times are ROS seconds and monotonic seconds."""
    def __init__(self, control_source='camera', max_capture_age_s=.15,
                 max_wall_age_s=1.):
        self.control_source = str(control_source).lower()
        self.max_capture_age_s = float(max_capture_age_s)
        self.max_wall_age_s = float(max_wall_age_s)
        if (not math.isfinite(self.max_capture_age_s) or self.max_capture_age_s <= 0 or
                not math.isfinite(self.max_wall_age_s) or self.max_wall_age_s <= 0):
            raise ValueError('viewer freshness limits must be positive and finite')
        self.image = None
        self.image_stamp = None
        self.image_wall = None
        self.frame_times = deque(maxlen=30)
        self.states = deque(maxlen=30)
        self.health = None
        self.health_time = None
        self.health_wall = None
        self.collision = None
        self.collision_wall = None
        self.depth_image = None
        self.depth_stamp = None
        self.depth_wall = None

    def update_image(self, image, capture, wall):
        capture, wall = _number(capture), _number(wall)
        if (capture is None or wall is None or not isinstance(image, np.ndarray) or
                image.dtype != np.uint8 or image.ndim != 3 or image.shape[2] != 3 or
                min(image.shape[:2]) < 1):
            self.image = None
            self.image_stamp = self.image_wall = None
            return
        if self.image_stamp is not None and capture < self.image_stamp - 1e-6:
            # A reset or out-of-order image cannot reuse earlier cached states.
            self.states.clear()
            self.health = self.collision = None
            self.frame_times.clear()
            self.image_wall = None
        if self.image_stamp is None or abs(capture - self.image_stamp) > 1e-6:
            self.frame_times.append(wall)
            self.image_wall = wall
        self.image = image.copy()
        self.image_stamp = capture

    def update_depth(self, image, capture, wall):
        capture, wall = _number(capture), _number(wall)
        if (capture is None or wall is None or not isinstance(image, np.ndarray) or
                image.dtype != np.uint8 or image.ndim != 3 or image.shape[2] != 3 or
                min(image.shape[:2]) < 1):
            self.depth_image = None
            self.depth_stamp = self.depth_wall = None
            return
        if self.depth_stamp is None or abs(capture - self.depth_stamp) > 1e-6:
            self.depth_wall = wall
        self.depth_image, self.depth_stamp = image.copy(), capture

    def update_state(self, data, capture, frame_id):
        capture = _number(capture)
        if capture is None or not isinstance(data, dict):
            return
        self.states.append((capture, frame_id, data))

    def update_health(self, data, ros_time, wall_time):
        self.health = data if isinstance(data, dict) and isinstance(data.get('tracks'), dict) else None
        self.health_time, self.health_wall = _number(ros_time), _number(wall_time)

    def update_collision(self, data, ros_time, wall_time):
        del ros_time  # The producer's ROS stamp, not receipt time, establishes freshness.
        status = data.get('status') if isinstance(data, dict) else None
        stamp = _number(data.get('stamp')) if isinstance(data, dict) else None
        pairs = data.get('pairs') if isinstance(data, dict) else None
        if status not in ('SAFE', 'ADVISORY', 'WARNING', 'CRITICAL', 'UNKNOWN') or stamp is None or not isinstance(pairs, list):
            self.collision = None
        else:
            self.collision = data
        self.collision_wall = _number(wall_time)

    def image_fresh(self, ros_time, wall_time):
        return (self.image is not None and
                _fresh(ros_time, self.image_stamp, self.max_capture_age_s) and
                _fresh(wall_time, self.image_wall, self.max_wall_age_s))

    def _health_fresh(self, ros_time, wall_time):
        return (self.health is not None and
                _fresh(ros_time, self.health_time, self.max_wall_age_s) and
                _fresh(wall_time, self.health_wall, self.max_wall_age_s))

    def _matching_state(self):
        if self.image_stamp is None:
            return None
        for capture, frame_id, data in reversed(self.states):
            if abs(capture - self.image_stamp) <= 1e-6:
                return data if frame_id == 'map' else None
        return None

    def _fps(self, wall_time):
        if (len(self.frame_times) < 2 or
                not _fresh(wall_time, self.frame_times[-1], self.max_wall_age_s)):
            return 0.
        elapsed = self.frame_times[-1] - self.frame_times[0]
        return (len(self.frame_times) - 1) / elapsed if elapsed > 0 else 0.

    def _track(self, key, state, ros_time, wall_time):
        if not self.image_fresh(ros_time, wall_time):
            return ('STALE' if self.image is not None else 'INVALID'), None
        if self.health is None:
            return 'INVALID', None
        if not self._health_fresh(ros_time, wall_time):
            return 'STALE', None
        track = self.health['tracks'].get(key)
        if not isinstance(track, dict):
            return 'INVALID', None
        if track.get('status') == 'LOST':
            return 'LOST', None
        age = _number(track.get('age_s'))
        if age is None or age < 0:
            return 'INVALID', None
        age += max(0., ros_time - self.health_time)
        if age > self.max_capture_age_s:
            return 'STALE', None
        if track.get('status') not in ('OK', 'DEGRADED') or track.get('low_confidence') is not False:
            return 'INVALID', None
        item = state.get(key) if isinstance(state, dict) else None
        if not isinstance(item, dict) or item.get('valid') is not True:
            return 'INVALID', None
        position, velocity = _vector(item.get('p')), _vector(item.get('v'))
        confidence = _number(item.get('confidence'))
        if position is None or velocity is None or confidence is None or not 0 <= confidence <= 1:
            return 'INVALID', None
        return 'TRACKED', (position, velocity, confidence, track.get('matched') is False)

    def _collision_lines(self, ros_time, wall_time):
        source = {'truth': 'SIM TRUTH', 'camera': 'CAMERA VISION'}.get(
            self.control_source, 'UNKNOWN')
        data = self.collision
        if (not data or not _fresh(ros_time, data['stamp'], self.max_wall_age_s) or
                not _fresh(wall_time, self.collision_wall, self.max_wall_age_s)):
            return [f'COLLISION: UNKNOWN | source: {source}']
        pairs = data['pairs']
        # A safe verdict is credible only when all six four-drone pairs are present.
        seen = set()
        valid = []
        levels = ('SAFE', 'ADVISORY', 'WARNING', 'CRITICAL', 'UNKNOWN')
        for pair in pairs:
            if not isinstance(pair, dict):
                continue
            a, b, level = pair.get('a'), pair.get('b'), pair.get('level')
            if a not in IDS or b not in IDS or a == b or level not in levels:
                continue
            key = tuple(sorted((a, b)))
            if key in seen:
                continue
            seen.add(key)
            distance = _number(pair.get('distance_m'))
            predicted = _number(pair.get('predicted_distance_m'))
            closest = _number(pair.get('time_to_closest_s'))
            valid.append((a, b, level, distance, predicted, closest))
        status = data['status']
        if status == 'SAFE' and (len(valid) != 6 or any(
                level != 'SAFE' or distance is None or predicted is None or closest is None
                for _, _, level, distance, predicted, closest in valid)):
            status = 'UNKNOWN'
        severity = {'CRITICAL': 0, 'WARNING': 1, 'ADVISORY': 2, 'UNKNOWN': 3, 'SAFE': 4}
        valid.sort(key=lambda pair: severity[pair[2]])
        lines = [f'COLLISION: {status} | source: {source}']
        for a, b, level, distance, predicted, closest in valid[:6]:
            fmt = lambda x: '--' if x is None else f'{x:.2f}'
            lines.append(f'{a}-{b} {level}  d={fmt(distance)}  pred={fmt(predicted)}  t={fmt(closest)}s')
        return lines

    def status_lines(self, ros_time, wall_time):
        source = {'truth': 'SIM TRUTH', 'camera': 'CAMERA VISION'}.get(
            self.control_source, 'UNKNOWN')
        lines = ['CAMERA: /vision/debug/image', f'CONTROL SOURCE: {source}']
        age = None if self.image_stamp is None else ros_time - self.image_stamp
        if age is None or not math.isfinite(age) or age < 0:
            age_text = 'UNAVAILABLE / FUTURE'
        else:
            age_text = f'{age * 1000:.0f} ms'
        capture = '--' if self.image_stamp is None else f'{self.image_stamp:.3f} s'
        lines.append(f'SIM CAPTURE: {capture} | SIM CAPTURE AGE: {age_text}')
        lines.append(f'RECEIVED FRAMES: {self._fps(wall_time):.1f} FPS WALL')
        if not self.image_fresh(ros_time, wall_time):
            lines.append('CAMERA FRAME: STALE / WAITING')
        elif self._health_fresh(ros_time, wall_time):
            lines.append('CAMERA HEALTH: ' + str(self.health.get('phase', 'UNKNOWN'))[:45])
        else:
            lines.append('CAMERA HEALTH: UNAVAILABLE / STALE')
        state = self._matching_state()
        for key in IDS:
            status, data = self._track(key, state, ros_time, wall_time)
            if data is None:
                lines.append(f'{key.upper()} {status} | position / velocity unavailable')
            else:
                p, v, confidence, predicted = data
                detail = ' (PREDICTED)' if predicted else ''
                lines.append(f'{key.upper()} {status}{detail} | confidence: {100 * confidence:.0f}%')
                lines.append(f'  MAP X={p[0]:+.3f} Y={p[1]:+.3f} Z={p[2]:+.3f} m')
                lines.append(f'  Vx={v[0]:+.3f} Vy={v[1]:+.3f} Vz={v[2]:+.3f} m/s')
        lines.extend(self._collision_lines(ros_time, wall_time))
        lines.append('Q / Esc: close viewer')
        return lines


def _fit(image, max_width=1000, max_height=800):
    height, width = image.shape[:2]
    scale = min(1., max_width / width, max_height / height)
    if scale < 1.:
        return cv2.resize(image, (max(1, round(width * scale)), max(1, round(height * scale))),
                          interpolation=cv2.INTER_AREA)
    return image


def _mask_invalid_overlays(image, model, ros_time, wall_time):
    """Hide untrustworthy text panels produced by rgbd_nodes.render_overlays.

    Bounding boxes and the rest of the real camera image remain visible. The
    panel geometry matches that renderer; it is applied before image scaling.
    """
    image = image.copy()
    height, width = image.shape[:2]
    panel_width, panel_height = min(235, width // 2 - 10), min(143, height // 2 - 24)
    if panel_width < 50 or panel_height < 25:
        return image
    states = model._matching_state()
    for index, key in enumerate(IDS):
        status, _ = model._track(key, states, ros_time, wall_time)
        if status == 'TRACKED':
            continue
        x = 6 if index % 2 == 0 else width - panel_width - 6
        y = 29 if index < 2 else height - panel_height - 6
        cv2.rectangle(image, (x, y), (x + panel_width, y + panel_height), (24, 25, 29), -1)
        cv2.putText(image, f'{key.upper()} {status}', (x + 5, y + 18),
                    cv2.FONT_HERSHEY_SIMPLEX, .40, (50, 180, 255), 1, cv2.LINE_AA)
    return image


def render_window(model, ros_time, wall_time):
    """Compose a BGR window image from the real annotated input and status."""
    if model.image is None:
        image = np.zeros((480, 640, 3), dtype=np.uint8)
    elif model.image_fresh(ros_time, wall_time):
        image = _fit(_mask_invalid_overlays(model.image, model, ros_time, wall_time))
    else:
        # The source overlay can itself contain coordinates; remove it entirely
        # once stale so an old result cannot be mistaken for a live estimate.
        image = np.zeros_like(_fit(model.image))
    if not model.image_fresh(ros_time, wall_time):
        cv2.putText(image, 'CAMERA STALE / WAITING', (12, min(35, image.shape[0]-1)),
                    cv2.FONT_HERSHEY_SIMPLEX, .6, (50, 180, 255), 1, cv2.LINE_AA)
    lines = model.status_lines(ros_time, wall_time)
    height, width = image.shape[:2]
    panel_width = 600
    result = np.zeros((max(height, 720, 35 + 24 * len(lines)), width + panel_width, 3), np.uint8)
    result[:height, :width] = image
    result[:, width:] = (25, 28, 33)
    for index, line in enumerate(lines):
        color = ((80, 90, 255) if any(word in line for word in ('CRITICAL', 'LOST', 'INVALID')) else
                 (30, 190, 255) if any(word in line for word in ('WARNING', 'STALE', 'UNKNOWN', 'SIM TRUTH')) else
                 (100, 225, 130) if 'TRACKED' in line else (225, 225, 225))
        cv2.putText(result, line[:85], (width + 12, 24 + index * 24),
                    cv2.FONT_HERSHEY_SIMPLEX, .50, color, 1, cv2.LINE_AA)
    return result


def render_depth(model, ros_time, wall_time):
    if (model.depth_image is not None and
            model.image_fresh(ros_time, wall_time) and
            abs(model.depth_stamp - model.image_stamp) <= 1e-6 and
            _fresh(ros_time, model.depth_stamp, model.max_capture_age_s) and
            _fresh(wall_time, model.depth_wall, model.max_wall_age_s)):
        return _fit(_mask_invalid_overlays(model.depth_image, model, ros_time, wall_time))
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.putText(image, 'DEPTH STALE / WAITING', (12, 35),
                cv2.FONT_HERSHEY_SIMPLEX, .6, (50, 180, 255), 1, cv2.LINE_AA)
    return image


class OpenCVViewer(Node):
    def __init__(self):
        super().__init__('opencv_viewer')
        self.declare_parameter('control_source', 'camera')
        self.declare_parameter('show_depth', False)
        self.declare_parameter('max_capture_age_s', .15)
        self.declare_parameter('max_wall_age_s', 1.)
        self.show_depth = bool(self.get_parameter('show_depth').value)
        self.model = ViewerModel(self.get_parameter('control_source').value,
                                 self.get_parameter('max_capture_age_s').value,
                                 self.get_parameter('max_wall_age_s').value)
        self.bridge = CvBridge()
        self.create_subscription(Image, '/vision/debug/image', self.on_image, IMAGE_QOS)
        if self.show_depth:
            self.create_subscription(Image, '/vision/depth/debug_image', self.on_depth, IMAGE_QOS)
        self.create_subscription(SwarmState, '/vision/tracked_state', self.on_state, IMAGE_QOS)
        self.create_subscription(String, '/vision/localization_status', self.on_health, 2)
        self.create_subscription(String, '/swarm/collision_status', self.on_collision, 2)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _decode(self, msg, update):
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            update(image, _stamp(msg.header.stamp), time.monotonic())
        except (CvBridgeError, ValueError, TypeError, AttributeError, cv2.error) as exc:
            update(None, None, None)
            self.get_logger().warning(f'Could not decode camera display image: {exc}')

    def on_image(self, msg):
        self._decode(msg, self.model.update_image)

    def on_depth(self, msg):
        self._decode(msg, self.model.update_depth)

    def on_state(self, msg):
        try:
            data = {}
            for drone in msg.drones:
                key = drone.drone_id
                if key not in IDS:
                    continue
                if key in data:
                    data[key] = {'valid': False}
                    continue
                data[key] = {'p': (drone.position.x, drone.position.y, drone.position.z),
                             'v': (drone.velocity.x, drone.velocity.y, drone.velocity.z),
                             'valid': bool(drone.valid), 'confidence': drone.confidence}
            self.model.update_state(data, _stamp(msg.header.stamp), msg.header.frame_id)
        except (TypeError, ValueError, AttributeError):
            self.get_logger().warning('Invalid camera tracked-state message')

    def on_health(self, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError, AttributeError):
            data = None
        self.model.update_health(data, self._now(), time.monotonic())

    def on_collision(self, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError, AttributeError):
            data = None
        self.model.update_collision(data, self._now(), time.monotonic())


def main():
    rclpy.init()
    node = None
    windows_started = False
    try:
        node = OpenCVViewer()
        if sys.platform.startswith('linux') and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
            node.get_logger().error('OpenCV viewer needs a graphical display (DISPLAY or WAYLAND_DISPLAY); disable the viewer for headless runs.')
            return
        try:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
            windows_started = True
            if node.show_depth:
                cv2.namedWindow(DEPTH_WINDOW, cv2.WINDOW_NORMAL)
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.01)
                now, wall = node._now(), time.monotonic()
                cv2.imshow(WINDOW, render_window(node.model, now, wall))
                if node.show_depth:
                    cv2.imshow(DEPTH_WINDOW, render_depth(node.model, now, wall))
                if cv2.waitKey(1) & 0xff in (ord('q'), 27):
                    break
                try:
                    if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                        break
                except cv2.error:
                    # Some OpenCV GUI backends cannot query window visibility;
                    # keyboard exit and frame display still work there.
                    pass
        except cv2.error as exc:
            node.get_logger().error(f'OpenCV could not create or update a display window: {exc}')
    except KeyboardInterrupt:
        pass
    finally:
        if windows_started:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
