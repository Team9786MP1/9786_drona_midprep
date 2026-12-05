"""ROS-independent helpers for the swarm dashboard.

Kept free of rclpy so it can be unit tested offline.
"""
import math

import numpy as np

from .gazebo_math import rotate_body_to_world

MAX_DRONES = 10
ALL_IDS = tuple(f'd{i}' for i in range(1, MAX_DRONES + 1))

LEVEL_ORDER = {'UNKNOWN': -1, 'SAFE': 0, 'ADVISORY': 1, 'WARNING': 2, 'CRITICAL': 3}


def quaternion_to_euler(x, y, z, w):
    """Aerospace ZYX Euler angles (roll, pitch, yaw) in radians."""
    n = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(n) or n < 1e-9:
        raise ValueError('invalid quaternion')
    x, y, z, w = x/n, y/n, z/n, w/n
    roll = math.atan2(2.0*(w*x + y*z), 1.0 - 2.0*(x*x + y*y))
    s = max(-1.0, min(1.0, 2.0*(w*y - z*x)))
    pitch = math.asin(s)
    yaw = math.atan2(2.0*(w*z + x*y), 1.0 - 2.0*(y*y + z*z))
    return roll, pitch, yaw


def odometry_summary(position, orientation, body_linear, body_angular):
    """Convert Gazebo odometry (body-frame twist) into dashboard values."""
    roll, pitch, yaw = quaternion_to_euler(*orientation)
    vw = rotate_body_to_world(body_linear, orientation)
    return {
        'p': [float(v) for v in position],
        'v': [float(v) for v in vw],
        'v_body': [float(v) for v in body_linear],
        'speed': math.sqrt(sum(v*v for v in vw)),
        'rpy_deg': [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)],
        'rates_deg': [math.degrees(float(v)) for v in body_angular],
    }


def per_drone_collision(report, ids=ALL_IDS):
    """Reduce the pairwise collision report to one entry per drone."""
    out = {d: {'level': 'UNKNOWN', 'nearest': None, 'distance_m': None,
               'predicted_distance_m': None, 'time_to_closest_s': None} for d in ids}
    if not isinstance(report, dict):
        return out
    for pair in report.get('pairs', []) or []:
        a, b = pair.get('a'), pair.get('b')
        level = pair.get('level', 'UNKNOWN')
        for me, other in ((a, b), (b, a)):
            if me not in out:
                continue
            entry = out[me]
            predicted = pair.get('predicted_distance_m')
            worse = LEVEL_ORDER.get(level, -1) > LEVEL_ORDER.get(entry['level'], -1)
            closer = (predicted is not None and
                      (entry['predicted_distance_m'] is None or
                       predicted < entry['predicted_distance_m']))
            if worse or (level == entry['level'] and closer):
                entry.update(level=level, nearest=other,
                             distance_m=pair.get('distance_m'),
                             predicted_distance_m=predicted,
                             time_to_closest_s=pair.get('time_to_closest_s'))
    return out


def nearest_neighbours(positions):
    """Current 3D nearest neighbour per drone from a {id: (x,y,z)} map."""
    out = {}
    for a, pa in positions.items():
        best = (None, None)
        for b, pb in positions.items():
            if a == b:
                continue
            d = math.dist(pa, pb)
            if best[1] is None or d < best[1]:
                best = (b, d)
        out[a] = {'nearest': best[0], 'distance_m': best[1]}
    return out


def image_to_bgr(encoding, width, height, step, data):
    """Decode a sensor_msgs/Image payload into a BGR uint8 array (no cv_bridge)."""
    enc = encoding.lower()
    buf = np.frombuffer(bytes(data), dtype=np.uint8)
    if enc in ('rgb8', 'bgr8'):
        img = buf.reshape(height, step)[:, :width*3].reshape(height, width, 3)
        return img[:, :, ::-1].copy() if enc == 'rgb8' else img.copy()
    if enc in ('rgba8', 'bgra8'):
        img = buf.reshape(height, step)[:, :width*4].reshape(height, width, 4)
        img = img[:, :, :3]
        return img[:, :, ::-1].copy() if enc == 'rgba8' else img.copy()
    if enc in ('mono8', '8uc1'):
        img = buf.reshape(height, step)[:, :width]
        return np.repeat(img[:, :, None], 3, axis=2)
    if enc in ('32fc1', '16uc1', 'mono16'):
        dtype = np.float32 if enc == '32fc1' else np.uint16
        size = np.dtype(dtype).itemsize
        rows = buf.reshape(height, step)[:, :width*size].copy()
        depth = rows.view(dtype).reshape(height, width).astype(np.float32)
        if enc != '32fc1':
            depth *= 0.001  # millimetres -> metres
        finite = np.isfinite(depth) & (depth > 0)
        out = np.zeros((height, width), dtype=np.uint8)
        if finite.any():
            lo, hi = np.percentile(depth[finite], (2, 98))
            span = max(hi - lo, 1e-6)
            out[finite] = np.clip(255 - (depth[finite] - lo) / span * 255, 0, 255).astype(np.uint8)
        try:
            import cv2
            return cv2.applyColorMap(out, cv2.COLORMAP_TURBO)
        except Exception:  # cv2 missing or no TURBO map
            return np.repeat(out[:, :, None], 3, axis=2)
    raise ValueError(f'unsupported image encoding {encoding}')


def finite_or_none(value):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None
