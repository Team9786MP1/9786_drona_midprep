"""Draw the generated marker world as its overhead Lenovo FHD WC sees it (test only).

Reads a world written by drona_swarm.world_builder (ArUco tags or WhyCon rings),
and draws the marker of every drone at any position and attitude: the camera
pose is taken from the SDF with Gazebo's conventions, the floor and drone
bodies are left plain. It does not reproduce Gazebo's lighting.
"""
import math
import xml.etree.ElementTree as ET

import cv2
import numpy as np


def rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def read_world(path):
    world = ET.parse(path).getroot().find('world')
    drones, camera = {}, None
    for model in world.findall('model'):
        name = model.get('name')
        if name.startswith('drone_'):
            pose = [float(v) for v in model.findtext('pose').split()]
            boxes, shapes = [], {}
            for link in model.findall('link'):
                for visual in link.findall('visual'):
                    vname = visual.get('name')
                    geo = visual.find('geometry')
                    grey = float(visual.findtext('material/diffuse').split()[0]) if visual.find('material/diffuse') is not None else 0.5
                    vpose = [float(v) for v in (visual.findtext('pose') or '0 0 0 0 0 0').split()]
                    if vname.startswith('aruco_'):
                        boxes.append((vname, vpose, [float(v) for v in geo.findtext('box/size').split()], grey))
                    elif vname.startswith('whycon_'):
                        part = vname.split('_')[1]
                        shapes[part] = {'pose': vpose, 'grey': grey,
                                        'box': [float(v) for v in geo.findtext('box/size').split()] if geo.find('box') is not None else None,
                                        'radius': float(geo.findtext('cylinder/radius')) if geo.find('cylinder') is not None else None,
                                        'length': float(geo.findtext('cylinder/length')) if geo.find('cylinder') is not None else None}
            drones[int(name.split('_')[1])] = {'pose': pose, 'boxes': boxes, 'shapes': shapes}
        sensor = model.find("link/sensor[@type='camera']")
        if name == 'overhead_c920' and sensor is not None:
            pose = [float(v) for v in model.findtext('pose').split()]
            link = rpy_matrix(*pose[3:])
            R = np.column_stack((-link[:, 1], -link[:, 2], link[:, 0]))
            width, height = int(sensor.findtext('camera/image/width')), int(sensor.findtext('camera/image/height'))
            hfov = float(sensor.findtext('camera/horizontal_fov'))
            focal = width / (2 * math.tan(hfov / 2))
            camera = {'pose': pose, 'R': R, 'T': np.array(pose[:3]), 'size': (width, height),
                      'K': np.array([[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1]])}
    return world, drones, camera


def _tag_picture(boxes, fine=0.0002, coarse=0.0008):
    plate = max(boxes, key=lambda b: b[2][0])
    half = plate[2][0] / 2
    n = int(round(2 * half / fine))
    picture = np.zeros((n, n), np.float32)
    for _, pose, size, grey in sorted(boxes, key=lambda b: b[1][2]):
        x0, x1 = (int(round((pose[0] + s * size[0] / 2 + half) / fine)) for s in (-1, 1))
        y0, y1 = (int(round((pose[1] + s * size[1] / 2 + half) / fine)) for s in (-1, 1))
        picture[x0:x1, y0:y1] = 255 * grey
    m = int(round(2 * half / coarse))
    return cv2.resize(picture, (m, m), interpolation=cv2.INTER_AREA), half, plate[1][2] + plate[2][2] / 2


def _ring_picture(shapes, fine=0.0002, coarse=0.0008):
    half = shapes['plate']['box'][0] / 2
    n = int(round(2 * half / fine))
    picture = np.full((n, n), 255 * shapes['plate']['grey'], np.float32)
    c = (n - 1) / 2
    for part in ('ring', 'centre'):
        cv2.circle(picture, (int(round(c * 16)), int(round(c * 16))), int(round(shapes[part]['radius'] / fine * 16)),
                   255 * shapes[part]['grey'], -1, cv2.LINE_AA, shift=4)
    m = int(round(2 * half / coarse))
    top = shapes['ring']['pose'][2] + shapes['ring']['length'] / 2
    return cv2.resize(picture, (m, m), interpolation=cv2.INTER_AREA), half, top


_CACHE = {}


def marker_picture(drone):
    key = id(drone)
    if key not in _CACHE:
        _CACHE[key] = _ring_picture(drone['shapes']) if drone['shapes'] else _tag_picture(drone['boxes'])
    return _CACHE[key]


def draw(camera, drones, poses=None, hidden=(), seed=0, scale=3, noise=2.0):
    """poses: number -> (x, y, z, roll, pitch, yaw) of the drone model origin."""
    width, height = camera['size']
    K = camera['K']
    canvas = np.full((height * scale, width * scale), 105, np.float32)
    for number, drone in sorted(drones.items()):
        if number in hidden:
            continue
        x, y, z, roll, pitch, yaw = (poses or {}).get(number, drone['pose'])
        body = rpy_matrix(roll, pitch, yaw)
        picture, half, top = marker_picture(drone)
        m = picture.shape[0]
        source = np.float32([[-0.5, -0.5], [m - 0.5, -0.5], [m - 0.5, m - 0.5], [-0.5, m - 0.5]])
        target = []
        behind = False
        for mx, my in ((-half, -half), (-half, half), (half, half), (half, -half)):
            c = camera['R'].T @ (body @ np.array([mx, my, top]) + np.array([x, y, z]) - camera['T'])
            if c[2] <= 0.05:
                behind = True
                break
            u, v = K[0, 0] * c[0] / c[2] + K[0, 2], K[1, 1] * c[1] / c[2] + K[1, 2]
            target.append((scale * (u + 0.5) - 0.5, scale * (v + 0.5) - 0.5))
        if behind:
            continue
        H = cv2.getPerspectiveTransform(source, np.float32(target))
        cv2.warpPerspective(picture, H, (width * scale, height * scale), dst=canvas, flags=cv2.INTER_LINEAR,
                            borderMode=cv2.BORDER_TRANSPARENT)
    image = cv2.resize(canvas, (width, height), interpolation=cv2.INTER_AREA)
    image = cv2.GaussianBlur(image, (0, 0), 0.6)
    image = 255.0 * np.power(np.clip(image, 0, 255) / 255.0, 1 / 2.2)
    if noise:
        image = image + np.random.default_rng(seed).normal(0, noise, image.shape)
    return np.clip(image, 0, 255).astype(np.uint8)
