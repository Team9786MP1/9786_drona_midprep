"""External camera -> /swarm/estimated_state for physical Pluto drones.

Two modes, chosen with the `mode` parameter:

  aruco       One overhead colour or mono camera. Every drone carries one ArUco
              marker; the marker id is the drone identity. Each marker is
              solved for its 3D position (solvePnP), moved into the map frame
              and filtered with a constant-velocity Kalman filter per axis.
              This node then publishes /swarm/estimated_state itself.

  rgbd_relay  An RGB-D camera and the existing colour-cap pipeline. This node
              only republishes the camera's topics on /arena/rgbd/* with the
              frame id and time stamps the existing vision nodes expect; they
              publish /swarm/estimated_state as they do in simulation.

Fail-closed rules in aruco mode (the safety supervisor lands on invalid data):
  * an id seen twice in one frame is ignored for that frame;
  * a measurement outside the arena, or far from the track, is rejected;
  * a drone is `valid` only while it is locked and was updated within
    lost_timeout seconds;
  * frames whose stamp is older than the last one are dropped.

Camera pose uses the same convention as vision_localization:
    P_map = R @ P_camera + T        (camera optical frame: x right, y down, z forward)
It is either given (camera_R, camera_T) or solved at start-up from ArUco
markers lying at known map positions (floor_marker_ids, floor_marker_xyz).
All positions are in the swarm's centred map frame (origin in the middle of
the arena), the same frame the mission and the safety supervisor use.

Camera notes (Lenovo FHD WC and similar USB webcams):
  * capture_fourcc MJPG is set before the size, or 720p arrives at about 10 fps;
  * autofocus is off and the focus fixed, or the calibration shifts in flight;
  * the intrinsics belong to one resolution: frames of another size are refused;
  * once the camera pose is known the node works out what the camera can see
    at the pads and at the top of the flight. If the flight area does not fit
    (coverage_policy: block) no drone is reported valid, so no mission starts.

Command-line tools (no camera or drone needed):
  ros2 run drona_swarm aruco_markers     printable tags for the configured ids
  ros2 run drona_swarm camera_coverage   what a camera sees at each height
"""
import array
import argparse
import json
import math
import os
import threading
import time

import cv2
import numpy as np


# --------------------------------------------------------------------------
# ROS-independent localisation core
# --------------------------------------------------------------------------
class AxisFilter:
    """Constant-velocity Kalman filter for one axis: state (position, velocity)."""

    def __init__(self, sigma_accel, sigma_meas, init_pos_std=0.05, init_vel_std=0.3):
        self.qa, self.r = sigma_accel ** 2, sigma_meas ** 2
        self.p0, self.v0 = init_pos_std ** 2, init_vel_std ** 2
        self.x = self.v = 0.0
        self.pxx = self.pxv = self.pvv = 0.0

    def start(self, position):
        self.x, self.v = float(position), 0.0
        self.pxx, self.pxv, self.pvv = self.p0, 0.0, self.v0

    def predict(self, dt):
        self.x += self.v * dt
        pxx = self.pxx + 2 * dt * self.pxv + dt * dt * self.pvv + self.qa * dt ** 4 / 4
        pxv = self.pxv + dt * self.pvv + self.qa * dt ** 3 / 2
        self.pvv += self.qa * dt * dt
        self.pxx, self.pxv = pxx, pxv

    def gate(self, z, sigmas, floor):
        return abs(z - self.x) <= sigmas * math.sqrt(self.pxx + self.r) + floor

    def update(self, z):
        s = self.pxx + self.r
        kx, kv = self.pxx / s, self.pxv / s
        y = z - self.x
        self.x += kx * y
        self.v += kv * y
        pxx, pxv = (1 - kx) * self.pxx, (1 - kx) * self.pxv
        self.pvv -= kv * self.pxv
        self.pxx, self.pxv = pxx, pxv


class DroneTrack:
    def __init__(self, cfg):
        self.cfg = cfg
        self.axes = [AxisFilter(cfg['sigma_accel_xy'], cfg['sigma_meas_xy']),
                     AxisFilter(cfg['sigma_accel_xy'], cfg['sigma_meas_xy']),
                     AxisFilter(cfg['sigma_accel_z'], cfg['sigma_meas_z'])]
        self.reset()

    def reset(self):
        self.locked = False
        self.pending = []
        self.filter_t = self.updated_t = None
        self.rejects = 0
        self.yaw = None
        self.quality = 0.0

    def measure(self, position, t, yaw=None, quality=1.0):
        """Returns '' when the measurement was used, else the reason it was not."""
        cfg = self.cfg
        if self.filter_t is not None and t <= self.filter_t:
            return 'out of order'
        if not self.locked:
            self.pending = [m for m in self.pending if t - m[0] <= cfg['lock_window_s']]
            self.pending.append((t, position))
            if len(self.pending) < cfg['lock_frames']:
                return 'locking'
            centre = [sum(m[1][k] for m in self.pending) / len(self.pending) for k in range(3)]
            if any(math.dist(m[1], centre) > cfg['lock_distance_m'] for m in self.pending):
                self.pending.pop(0)
                return 'locking (unstable)'
            for axis, value in zip(self.axes, position):
                axis.start(value)
            self.locked, self.pending, self.rejects = True, [], 0
        else:
            dt = min(t - self.filter_t, cfg['max_dt_s'])
            for axis in self.axes:
                axis.predict(dt)
            if not all(axis.gate(z, cfg['gate_sigmas'], cfg['gate_floor_m'])
                       for axis, z in zip(self.axes, position)):
                self.rejects += 1
                self.filter_t = t
                if self.rejects >= cfg['max_rejects']:
                    self.reset()
                    return 'gate: track dropped'
                return 'gate: outlier rejected'
            for axis, z in zip(self.axes, position):
                axis.update(z)
            self.rejects = 0
        self.filter_t = self.updated_t = t
        self.yaw, self.quality = yaw, quality
        return ''

    def state(self, now, bounds):
        cfg = self.cfg
        if not self.locked or self.updated_t is None:
            return {'p': (0., 0., 0.), 'v': (0., 0., 0.), 'valid': False, 'confidence': 0.0,
                    'status': 'LOST', 'age': None}
        age = now - self.updated_t
        ahead = max(0.0, min(now - self.filter_t, cfg['max_prediction_s']))
        p = tuple(axis.x + axis.v * ahead for axis in self.axes)
        v = tuple(axis.v for axis in self.axes)
        inside = all(lo <= value <= hi for value, (lo, hi) in zip(p, bounds))
        finite = all(math.isfinite(value) for value in p + v)
        valid = bool(finite and inside and 0.0 <= age <= cfg['lost_timeout_s'])
        status = ('OK' if valid and age <= cfg['ok_timeout_s'] else 'DEGRADED' if valid else 'LOST')
        confidence = self.quality * max(0.0, 1.0 - age / 0.5) if valid else 0.0
        return {'p': p, 'v': v, 'valid': valid, 'confidence': float(confidence),
                'status': status, 'age': age}


def marker_object_points(size):
    h = size / 2.0
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)


def refine_quad_edges(gray, quad, cells=6, samples=9, passes=2, contrast=20.0):
    """Corners of a tag from the sub-pixel positions of its four straight edges.

    Each side of the black square is located where the brightness crosses
    half-way between the black border and the white margin, a line is fitted
    to every side, and the corners are the intersections. Unlike a corner
    search, this stays on the tag when the white margin is only a few pixels
    wide, and it does not pull the corners inwards on a slightly blurred image.

    gray must be proportional to light (see make_detector, which undoes the
    camera's gamma first). contrast is the smallest black-to-white step taken
    as an edge. Returns None when an edge cannot be found.
    """
    quad = np.asarray(quad, dtype=np.float64).reshape(4, 2).copy()
    for _ in range(passes):
        centre = quad.mean(axis=0)
        side = float(np.mean([np.linalg.norm(quad[k] - quad[(k + 1) % 4]) for k in range(4)]))
        if side < 8.0:
            return None
        reach = float(np.clip(0.55 * side / cells, 1.5, 4.0))   # stays inside the black border and the white margin
        offsets = np.arange(-reach, reach + 1e-9, 0.25)
        lines = []
        for k in range(4):
            a, b = quad[k], quad[(k + 1) % 4]
            along = (b - a) / max(float(np.linalg.norm(b - a)), 1e-9)
            normal = np.array([along[1], -along[0]])
            if float(np.dot(normal, (a + b) / 2 - centre)) < 0:
                normal = -normal                                 # points out of the square
            bases = a[None, :] + np.linspace(0.18, 0.82, samples)[:, None] * (b - a)[None, :]
            xy = bases[:, None, :] + offsets[None, :, None] * normal[None, None, :]
            profiles = cv2.remap(gray, xy[..., 0].astype(np.float32), xy[..., 1].astype(np.float32),
                                 cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).astype(np.float64)
            points = []
            for base, profile in zip(bases, profiles):
                dark, light = profile[:3].mean(), profile[-3:].mean()
                if light - dark < contrast:
                    continue
                level = (dark + light) / 2
                rising = np.nonzero((profile[:-1] < level) & (profile[1:] >= level))[0]
                if not len(rising):
                    continue
                i = int(rising[np.argmin(np.abs(offsets[rising]))])
                step = offsets[i] + 0.25 * (level - profile[i]) / (profile[i + 1] - profile[i])
                points.append(base + step * normal)
            if len(points) < 4:
                return None
            points = np.array(points)
            mean = points.mean(axis=0)
            lines.append((mean, np.linalg.svd(points - mean)[2][0]))
        corners = []
        for k in range(4):
            (p1, d1), (p2, d2) = lines[k - 1], lines[k]          # corner k joins side k-1 and side k
            A = np.array([d1, -d2]).T
            if abs(float(np.linalg.det(A))) < 1e-6:
                return None
            corners.append(p1 + np.linalg.solve(A, p2 - p1)[0] * d1)
        corners = np.array(corners)
        if float(np.abs(corners - quad).max()) > 3.0:
            return None
        quad = corners
    return quad


def refine_quad_corners(gray, quad, cells=6):
    """Fallback: corner search with a window no wider than the tag's own cells.
    (The detector's fixed 11 px window drifts to the edge of the white margin
    when a tag is only about 25 px wide.)"""
    corners = np.asarray(quad, dtype=np.float32).reshape(4, 1, 2).copy()
    side = float(np.mean([np.linalg.norm(corners[k, 0] - corners[(k + 1) % 4, 0]) for k in range(4)]))
    window = int(max(2, min(5, int(0.5 * side / cells + 0.5))))
    cv2.cornerSubPix(gray, corners, (window, window), (-1, -1),
                     (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
    return corners.reshape(4, 2)


def make_detector(dictionary_name, gamma=1.0):
    """ArUco detector for both the OpenCV 4.7+ API and the older one.

    Returns f(gray) -> (corners, ids). Corners are refined here, not by
    OpenCV: whole-pixel corners cost centimetres of height at 2 m, and
    OpenCV 4.6's own sub-pixel step misplaces the corners of a small tag
    with a narrow white margin by up to a third of its size.

    gamma is the encoding of the image: 2.2 for a camera or a renderer, 1.0
    for brightness proportional to light. Blur mixes light, not encoded
    values, so the encoding is undone before the edges are placed. Ignoring it
    puts every edge about a quarter of a pixel inside the black square: a
    25 px tag then reads 1.5% small, 4 to 5 cm of height from 3 m (measured
    on Gazebo frames).
    """
    aruco = cv2.aruco
    if not hasattr(aruco, dictionary_name):
        raise ValueError('Unknown ArUco dictionary: ' + dictionary_name)
    code = getattr(aruco, dictionary_name)
    dictionary = (aruco.getPredefinedDictionary(code) if hasattr(aruco, 'getPredefinedDictionary')
                  else aruco.Dictionary_get(code))
    cells = int(dictionary.markerSize) + 2
    modern = hasattr(aruco, 'ArucoDetector')
    parameters = aruco.DetectorParameters() if modern else aruco.DetectorParameters_create()
    parameters.cornerRefinementMethod = aruco.CORNER_REFINE_NONE
    # Tags are 17-96 px wide at 1280 px: skip smaller and larger candidates ( ~15 % faster, measured ).
    parameters.minMarkerPerimeterRate, parameters.maxMarkerPerimeterRate = 0.055, 0.3
    if os.environ.get('ARUCO_FAST_THRESHOLD', '0') == '1':   # two threshold scales: ~2x faster, test first
        parameters.adaptiveThreshWinSizeMin, parameters.adaptiveThreshWinSizeMax = 7, 17
        parameters.adaptiveThreshWinSizeStep = 10
    if modern:
        detector = aruco.ArucoDetector(dictionary, parameters)
        find = lambda gray: detector.detectMarkers(gray)[:2]                                # noqa: E731
    else:
        find = lambda gray: aruco.detectMarkers(gray, dictionary, parameters=parameters)[:2]  # noqa: E731

    linear = None if gamma == 1.0 else (255.0 * np.power(np.arange(256) / 255.0, gamma)).astype(np.float32)
    contrast = 20.0 if gamma == 1.0 else 8.0

    def detect(gray):
        corners, ids = find(gray)
        refined = []
        light = gray if linear is None or gray.dtype != np.uint8 or not len(corners) else linear[gray]
        for quad in corners:
            quad = np.asarray(quad, dtype=np.float64).reshape(4, 2)
            better = refine_quad_edges(light, quad, cells, contrast=contrast)
            if better is None:
                better = refine_quad_corners(gray, quad, cells)
            refined.append(better.astype(np.float32).reshape(1, 4, 2))
        return refined, ids
    return detect


def solve_camera_pose(pixels, map_points, K, dist):
    """Camera pose from >= 4 known map points: returns R, T, reprojection error [px]."""
    pixels = np.asarray(pixels, dtype=np.float64).reshape(-1, 1, 2)
    points = np.asarray(map_points, dtype=np.float64).reshape(-1, 1, 3)
    if len(points) < 4:
        raise ValueError('camera pose needs at least four reference points')
    ok, rvec, tvec = cv2.solvePnP(points, pixels, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError('solvePnP failed on the floor reference markers')
    projected, _ = cv2.projectPoints(points, rvec, tvec, K, dist)
    error = float(np.sqrt(np.mean(np.sum((projected - pixels) ** 2, axis=2))))
    R_cw, _ = cv2.Rodrigues(rvec)
    R = R_cw.T
    return R, -R @ tvec.reshape(3), error


# ----- camera coverage -----------------------------------------------------
def footprint(K, dist, R, T, size, z, margin_px=0.0, per_side=10):
    """Map-frame outline of what the camera sees on the horizontal plane at
    height z, staying margin_px inside the image. None if the image is too
    small for the margin or the plane is not wholly in front of the camera."""
    width, height = size
    m = float(margin_px)
    if 2.0 * m >= min(width, height) - 1:
        return None
    xs = np.linspace(m, width - 1 - m, per_side + 1)
    ys = np.linspace(m, height - 1 - m, per_side + 1)
    border = ([(x, m) for x in xs[:-1]] + [(width - 1 - m, y) for y in ys[:-1]] +
              [(x, height - 1 - m) for x in xs[::-1][:-1]] + [(m, y) for y in ys[::-1][:-1]])
    rays = cv2.undistortPoints(np.array(border, dtype=np.float64).reshape(-1, 1, 2), K, dist).reshape(-1, 2)
    outline = []
    for u, v in rays:
        direction = R @ np.array([u, v, 1.0])
        scale = (z - T[2]) / direction[2] if abs(direction[2]) > 1e-9 else -1.0
        if scale <= 0.0:
            return None
        point = T + scale * direction
        outline.append((point[0], point[1]))
    return np.array(outline, dtype=np.float32).reshape(-1, 1, 2)


def rectangle_fits(outline, half_x, half_y):
    """True if the map rectangle |x| <= half_x, |y| <= half_y lies inside the outline."""
    return all(cv2.pointPolygonTest(outline, (float(sx * half_x), float(sy * half_y)), False) >= 0
               for sx in (-1, 1) for sy in (-1, 1))


def _largest(test, upper=20.0):
    if not test(0.0):
        return 0.0
    low, high = 0.0, upper
    for _ in range(40):
        middle = (low + high) / 2.0
        low, high = (middle, high) if test(middle) else (low, middle)
    return low


def coverage_report(K, dist, R, T, size, marker_size, marker_height=0.0, envelope=(0.0, 0.0),
                    z_max=1.5, min_marker_px=22.0):
    """What the camera can see at the pads, at 1 m and at the top of the flight.

    Per height: how far a drone may be from the map origin along X, along Y and
    in a centred square while its whole marker stays in the image, and how many
    pixels the marker spans. `envelope` (half-widths in X and Y) is the area
    the flight needs; a problem is listed for every height it does not fit.
    """
    K, dist = np.asarray(K, dtype=np.float64).reshape(3, 3), np.asarray(dist, dtype=np.float64).reshape(-1)
    R, T = np.asarray(R, dtype=np.float64).reshape(3, 3), np.asarray(T, dtype=np.float64).reshape(3)
    focal = (K[0, 0] + K[1, 1]) / 2.0
    heights = sorted({0.0, float(z_max)} | ({1.0} if z_max > 1.0 else set()))
    levels, problems = [], []
    need_x, need_y = float(envelope[0]), float(envelope[1])
    for z in heights:
        plane = z + marker_height
        depth = float((R.T @ (np.array([0.0, 0.0, plane]) - T))[2])
        level = {'z': z, 'x': 0.0, 'y': 0.0, 'square': 0.0, 'marker_px': None, 'fits': None}
        if depth > 0.05:
            level['marker_px'] = focal * marker_size / depth
            outline = footprint(K, dist, R, T, size, plane, 0.7071 * level['marker_px'] + 6.0)
            if outline is not None:
                level['x'] = _largest(lambda a: rectangle_fits(outline, a, 0.0))
                level['y'] = _largest(lambda a: rectangle_fits(outline, 0.0, a))
                level['square'] = _largest(lambda a: rectangle_fits(outline, a, a))
                if need_x > 0.0 and need_y > 0.0:
                    level['fits'] = rectangle_fits(outline, need_x, need_y)
        if need_x > 0.0 and need_y > 0.0 and not level['fits']:
            level['fits'] = False
            problems.append('at %.2f m the camera sees +-%.2f m in X and +-%.2f m in Y; the flight area needs '
                            '+-%.2f m and +-%.2f m' % (z, level['x'], level['y'], need_x, need_y))
        levels.append(level)
    floor_px = levels[0]['marker_px']
    warnings = []
    if floor_px is not None and floor_px < min_marker_px:
        warnings.append('the marker is only %.0f px wide on the pads (want %.0f or more): print a larger tag '
                        'or capture at a higher resolution' % (floor_px, min_marker_px))
    return {'levels': levels, 'problems': problems, 'warnings': warnings, 'ok': not problems,
            'envelope': [need_x, need_y], 'z_max': float(z_max),
            'largest_square_at_top': levels[-1]['square']}


def format_coverage(report):
    lines = ['height [m]   visible X [m]   visible Y [m]   centred square [m]   marker [px]   flight area fits']
    for level in report['levels']:
        fits = '-' if level['fits'] is None else 'yes' if level['fits'] else 'NO'
        pixels = '-' if level['marker_px'] is None else '%.0f' % level['marker_px']
        lines.append('%8.2f      +-%5.2f         +-%5.2f          +-%5.2f            %5s          %s'
                     % (level['z'], level['x'], level['y'], level['square'], pixels, fits))
    lines += ['PROBLEM: ' + text for text in report['problems']]
    lines += ['WARNING: ' + text for text in report['warnings']]
    return lines


def nominal_c920(width=1280, height=720):
    """Placeholder intrinsics of a generic 70.4-degree webcam. Real
    flights need a checkerboard calibration at the capture resolution."""
    focal = 907.0 * width / 1280.0
    return np.array([[focal, 0.0, width / 2.0], [0.0, focal, height / 2.0], [0.0, 0.0, 1.0]])


def downward_pose(camera_height, long_side='x'):
    """R, T of a camera looking straight down from above the map origin."""
    if long_side == 'x':
        R = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
    elif long_side == 'y':
        R = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    else:
        raise ValueError("long_side must be 'x' or 'y'")
    return R, np.array([0.0, 0.0, float(camera_height)])


# ----- camera capture ------------------------------------------------------
def fourcc_code(text):
    text = (text or '').strip()
    if len(text) != 4:
        raise ValueError('capture_fourcc must have four characters, for example MJPG')
    return ord(text[0]) | ord(text[1]) << 8 | ord(text[2]) << 16 | ord(text[3]) << 24


def fourcc_text(code):
    code = int(code)
    text = ''.join(chr((code >> shift) & 0xFF) for shift in (0, 8, 16, 24))
    return text if text.isprintable() and text.strip() else '?'


def open_camera(source, width=0, height=0, fps=0.0, fourcc='MJPG', autofocus=False, focus=0,
                exposure=0, factory=None):
    """Open a camera for tracking. Returns (capture, info).

    For a local device (index or /dev/video*) the V4L2 backend is used and the
    pixel format is set BEFORE the size: a USB webcam such as the Lenovo FHD WC gives 30 fps at 720p
    only in MJPG, and about 10 fps otherwise. Autofocus is switched off because
    refocusing in flight changes the calibration. exposure > 0 fixes the
    exposure (V4L2 units of 0.1 ms); 0 leaves it automatic.
    """
    factory = factory or cv2.VideoCapture
    text = str(source).strip()
    device = int(text) if text.lstrip('-').isdigit() else text
    local = isinstance(device, int) or text.startswith('/dev/')
    capture = factory(device, cv2.CAP_V4L2) if local else factory(device)
    if local and not capture.isOpened():
        capture = factory(device)                       # another backend, if V4L2 is not built in
    if not capture.isOpened():
        raise RuntimeError(f'Cannot open camera {text!r}')
    if local:
        if (fourcc or '').strip():
            capture.set(cv2.CAP_PROP_FOURCC, fourcc_code(fourcc))
        if width:
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
        if height:
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
        if fps:
            capture.set(cv2.CAP_PROP_FPS, float(fps))
        capture.set(cv2.CAP_PROP_AUTOFOCUS, 1.0 if autofocus else 0.0)
        if not autofocus:
            capture.set(cv2.CAP_PROP_FOCUS, float(focus))
        if exposure and exposure > 0:
            capture.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1.0)        # V4L2: 1 = manual, 3 = automatic
            capture.set(cv2.CAP_PROP_EXPOSURE, float(exposure))
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1.0)
    info = {'source': text, 'local_device': local,
            'width': int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)),
            'height': int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)),
            'fps_reported': float(capture.get(cv2.CAP_PROP_FPS)),
            'fourcc': fourcc_text(capture.get(cv2.CAP_PROP_FOURCC)),
            'requested': {'width': int(width), 'height': int(height), 'fps': float(fps), 'fourcc': fourcc},
            'fps_measured': None}
    return capture, info


# ----- printable markers ---------------------------------------------------
MIN_BORDER_RATIO = 0.15      # white border / tag side below which OpenCV 4.6 starts to miss tags on a dark body
AUTO_BORDER_RATIO = 0.20


def make_marker_sheet(dictionary_name, marker_id, size_mm, margin_mm=0.0, dpi=300, label=''):
    """Printable ArUco marker: black square of size_mm with a white border.
    Printed at `dpi` (100% scale) the black square measures size_mm.

    The white border is part of the tag: against a dark drone body the detector
    needs it to be at least 15% of the tag side (measured on rendered scenes,
    OpenCV 4.6). margin_mm 0 gives 20%. Cut at the corner marks, not closer."""
    if not margin_mm or margin_mm <= 0:
        margin_mm = AUTO_BORDER_RATIO * size_mm
    aruco = cv2.aruco
    if not hasattr(aruco, dictionary_name):
        raise ValueError('Unknown ArUco dictionary: ' + dictionary_name)
    code = getattr(aruco, dictionary_name)
    dictionary = (aruco.getPredefinedDictionary(code) if hasattr(aruco, 'getPredefinedDictionary')
                  else aruco.Dictionary_get(code))
    side = int(round(size_mm / 25.4 * dpi))
    margin = int(round(margin_mm / 25.4 * dpi))
    strip = int(round(8.0 / 25.4 * dpi)) if label else 0
    marker = (aruco.generateImageMarker(dictionary, int(marker_id), side)
              if hasattr(aruco, 'generateImageMarker') else aruco.drawMarker(dictionary, int(marker_id), side))
    sheet = np.full((side + 2 * margin + strip, side + 2 * margin), 255, np.uint8)
    sheet[margin:margin + side, margin:margin + side] = marker
    tick, right, bottom = max(4, margin // 4), sheet.shape[1] - 1, side + 2 * margin - 1
    for x, y, dx, dy in ((0, 0, 1, 1), (right, 0, -1, 1), (0, bottom, 1, -1), (right, bottom, -1, -1)):
        cv2.line(sheet, (x, y), (x + dx * tick, y), 150, 2)                             # crop marks: a closed
        cv2.line(sheet, (x, y), (x, y + dy * tick), 150, 2)                             # frame would look like a tag
    if label:
        cv2.putText(sheet, label, (max(4, margin // 3), side + 2 * margin + int(strip * 0.65)),
                    cv2.FONT_HERSHEY_SIMPLEX, strip / 75.0, 0, max(1, strip // 40), cv2.LINE_AA)
    return sheet


TRACK_DEFAULTS = {
    'sigma_accel_xy': 1.5, 'sigma_accel_z': 0.8, 'sigma_meas_xy': 0.015, 'sigma_meas_z': 0.05,
    'gate_sigmas': 4.0, 'gate_floor_m': 0.08, 'max_rejects': 8,
    'lock_frames': 4, 'lock_window_s': 0.6, 'lock_distance_m': 0.10,
    'ok_timeout_s': 0.10, 'lost_timeout_s': 0.20, 'max_prediction_s': 0.20, 'max_dt_s': 0.5,
}


class ArucoLocalizer:
    """Images in, per-drone map-frame states out. No ROS types."""

    def __init__(self, drone_ids, marker_ids, marker_size, dictionary='DICT_4X4_50',
                 marker_height=0.0, marker_yaw_offset=0.0, bounds=None,
                 floor_ids=(), floor_points=(), calibration_frames=20,
                 max_reprojection_px=4.0, track=None, envelope=(0.0, 0.0), envelope_z_max=1.5,
                 min_marker_px=22.0, coverage_policy='block', image_gamma=1.0):
        if len(drone_ids) != len(marker_ids) or len(set(marker_ids)) != len(marker_ids):
            raise ValueError('need one distinct ArUco id per drone')
        if set(marker_ids) & set(floor_ids):
            raise ValueError('a floor reference id is also used on a drone')
        if floor_ids and (len(floor_ids) < 4 or len(floor_ids) != len(floor_points)):
            raise ValueError('floor calibration needs four or more ids with one xyz each')
        if coverage_policy not in ('block', 'warn', 'off'):
            raise ValueError("coverage_policy must be 'block', 'warn' or 'off'")
        self.ids = list(drone_ids)
        self.by_marker = {int(m): d for d, m in zip(drone_ids, marker_ids)}
        self.marker_size = float(marker_size)
        self.object_points = marker_object_points(float(marker_size))
        self.envelope = (float(envelope[0]), float(envelope[1]))
        self.envelope_z_max = float(envelope_z_max)
        self.min_marker_px = float(min_marker_px)
        self.coverage_policy = coverage_policy
        self.coverage = None                # filled once the camera pose and image size are known
        self.coverage_block = None
        self.external_block = None
        self.intrinsics_size = None
        self.image_size = None
        self.detect = make_detector(dictionary, gamma=float(image_gamma))
        self.marker_height = float(marker_height)
        self.marker_yaw_offset = float(marker_yaw_offset)
        self.bounds = bounds or ((-1.5, 1.5), (-1.5, 1.5), (-0.1, 3.05))
        self.floor = {int(i): tuple(float(v) for v in p) for i, p in zip(floor_ids, floor_points)}
        self.calibration_frames = int(calibration_frames)
        self.max_reprojection = float(max_reprojection_px)
        cfg = dict(TRACK_DEFAULTS)
        cfg.update(track or {})
        self.tracks = {d: DroneTrack(cfg) for d in self.ids}
        self.K = self.dist = self.R = self.T = None
        self.floor_samples = []
        self.calibration_error = None
        self.last_capture = None
        self.rejected_frames = 0
        self.reason = 'waiting for camera intrinsics'
        self.last_seen = {}
        self.last_corners = []

    # ----- configuration -----
    def set_intrinsics(self, K, dist, size=None):
        """size = (width, height) the intrinsics were calibrated at; frames of
        any other size are then refused."""
        K = np.asarray(K, dtype=np.float64).reshape(3, 3)
        if not np.all(np.isfinite(K)) or K[0, 0] <= 0 or K[1, 1] <= 0:
            raise ValueError('Camera focal lengths must be positive and finite')
        self.K = K
        self.dist = np.asarray(dist, dtype=np.float64).reshape(-1)
        self.intrinsics_size = (int(size[0]), int(size[1])) if size and size[0] > 0 and size[1] > 0 else None
        self.coverage = self.coverage_block = None

    def set_extrinsics(self, R, T):
        R = np.asarray(R, dtype=np.float64).reshape(3, 3)
        if np.linalg.norm(R.T @ R - np.eye(3)) > 1e-3 or np.linalg.det(R) < 0.99:
            raise ValueError('camera_R is not a rotation matrix')
        self.R, self.T = R, np.asarray(T, dtype=np.float64).reshape(3)
        self.coverage = self.coverage_block = None

    def block(self, reason):
        """Report every drone invalid while a camera fault found outside lasts; None clears it."""
        self.external_block = reason or None

    @property
    def block_reason(self):
        return self.external_block or self.coverage_block

    def update_coverage(self):
        if self.coverage_policy == 'off' or not self.calibrated or self.image_size is None:
            return
        self.coverage = coverage_report(self.K, self.dist, self.R, self.T, self.image_size,
                                        self.marker_size, self.marker_height, self.envelope,
                                        self.envelope_z_max, self.min_marker_px)
        self.coverage_block = None
        if not self.coverage['ok'] and self.coverage_policy == 'block':
            self.coverage_block = 'camera does not cover the flight area: ' + '; '.join(self.coverage['problems'])

    def reset(self):
        for track in self.tracks.values():
            track.reset()

    @property
    def calibrated(self):
        return self.K is not None and self.R is not None

    # ----- per frame -----
    def process(self, image, capture_t):
        """Detect markers in one frame taken at capture_t. Returns a list of notes."""
        notes = []
        if self.K is None:
            self.reason = 'waiting for camera intrinsics'
            return [self.reason]
        size = (int(image.shape[1]), int(image.shape[0]))
        if self.intrinsics_size is not None and size != self.intrinsics_size:
            self.rejected_frames += 1
            self.reason = ('image is %dx%d but the camera calibration is for %dx%d'
                           % (size + self.intrinsics_size))
            return [self.reason]
        if size != self.image_size:
            self.image_size, self.coverage = size, None
        if self.last_capture is not None and capture_t <= self.last_capture:
            self.rejected_frames += 1
            return ['frame older than the previous one']
        self.last_capture = capture_t
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids = self.detect(gray)
        ids = [] if ids is None else [int(v) for v in np.asarray(ids).reshape(-1)]
        self.last_corners = list(zip(ids, corners))
        seen = {}
        for marker_id, quad in zip(ids, corners):
            seen.setdefault(marker_id, []).append(np.asarray(quad, dtype=np.float64).reshape(4, 2))
        if self.R is None:
            notes.append(self._calibrate(seen))
            self.reason = notes[-1]
            return notes
        if self.coverage is None:
            self.update_coverage()
        self.last_seen = {}
        for marker_id, drone_id in self.by_marker.items():
            quads = seen.get(marker_id, [])
            if not quads:
                notes.append(f'{drone_id}: marker not detected')   # so 'nominal' never hides a missing drone
                continue
            if len(quads) > 1:
                notes.append(f'{drone_id}: marker id {marker_id} seen {len(quads)} times, ignored')
                continue
            ok, rvec, tvec = cv2.solvePnP(self.object_points, quads[0].reshape(4, 1, 2), self.K,
                                          self.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok or not np.all(np.isfinite(tvec)) or float(tvec.reshape(3)[2]) <= 0.0:
                notes.append(f'{drone_id}: pose solve failed')
                continue
            projected, _ = cv2.projectPoints(self.object_points, rvec, tvec, self.K, self.dist)
            error = float(np.sqrt(np.mean(np.sum((projected.reshape(4, 2) - quads[0]) ** 2, axis=1))))
            if not math.isfinite(error) or error > self.max_reprojection:
                notes.append(f'{drone_id}: reprojection error rejected')
                continue
            marker = self.R @ tvec.reshape(3) + self.T
            body = (float(marker[0]), float(marker[1]), float(marker[2]) - self.marker_height)
            if not all(lo - 0.15 <= value <= hi + 0.15 for value, (lo, hi) in zip(body, self.bounds)):
                notes.append(f'{drone_id}: measurement outside the arena, rejected '
                             f'( x {body[0]:+.2f} y {body[1]:+.2f} z {body[2]:+.2f} )')
                continue
            yaw = self._marker_yaw(quads[0], float(marker[2])) + self.marker_yaw_offset
            side = float(np.mean(np.linalg.norm(quads[0] - np.roll(quads[0], 1, axis=0), axis=1)))
            quality = max(0.0, min(1.0, side / 20.0))        # full confidence from 20 px a side
            problem = self.tracks[drone_id].measure(body, capture_t, yaw=yaw, quality=quality)
            self.last_seen[drone_id] = body
            if problem:
                notes.append(f'{drone_id}: {problem}')
        self.reason = '; '.join(notes) if notes else 'nominal'
        return notes

    def _marker_yaw(self, quad, marker_z):
        """Direction of the marker's top edge in the map. The four corners are
        cast onto the horizontal plane at the marker's height, which avoids the
        tilt ambiguity a small square has in a full pose solution."""
        rays = cv2.undistortPoints(quad.reshape(4, 1, 2), self.K, self.dist).reshape(4, 2)
        points = []
        for u, v in rays:
            direction = self.R @ np.array([u, v, 1.0])
            if abs(direction[2]) < 1e-9:
                return 0.0
            points.append(self.T + direction * (marker_z - self.T[2]) / direction[2])
        edge = (points[1] - points[0]) + (points[2] - points[3])     # left -> right, top and bottom
        return math.atan2(float(edge[1]), float(edge[0]))

    def _calibrate(self, seen):
        if not self.floor:
            return 'camera pose not configured (camera_R / camera_T or floor markers)'
        centres = {}
        for marker_id in self.floor:
            quads = seen.get(marker_id, [])
            if len(quads) != 1:
                self.floor_samples = []
                return f'calibrating: floor marker {marker_id} not visible exactly once'
            centres[marker_id] = quads[0].mean(axis=0)
        self.floor_samples.append(centres)
        if len(self.floor_samples) < self.calibration_frames:
            return f'calibrating: {len(self.floor_samples)}/{self.calibration_frames} frames'
        order = sorted(self.floor)
        pixels = [np.mean([s[i] for s in self.floor_samples], axis=0) for i in order]
        R, T, error = solve_camera_pose(pixels, [self.floor[i] for i in order], self.K, self.dist)
        self.floor_samples = []
        self.calibration_error = error
        if error > self.max_reprojection:
            return f'calibrating: reprojection error {error:.1f} px too large, retrying'
        self.R, self.T = R, T
        self.coverage = self.coverage_block = None
        return f'camera pose solved from floor markers ({error:.2f} px)'

    # ----- outputs -----
    def states(self, now):
        states = {d: track.state(now, self.bounds) for d, track in self.tracks.items()}
        if self.block_reason:
            for state in states.values():
                state.update(valid=False, confidence=0.0)
        return states

    def phase(self, states):
        if self.block_reason:
            return 'BLOCKED'
        if not self.calibrated:
            return 'CALIBRATING'
        if not all(track.locked for track in self.tracks.values()):
            return 'WAITING_STABLE_VISION'
        if any(s['status'] == 'LOST' for s in states.values()):
            return 'LOST'
        return 'DEGRADED' if any(s['status'] == 'DEGRADED' for s in states.values()) else 'TRACKING'

    def yaws(self, now, max_age=0.5):
        return {d: track.yaw for d, track in self.tracks.items()
                if track.locked and track.yaw is not None and track.updated_t is not None
                and now - track.updated_t <= max_age}

    def pixel(self, point):
        """Map-frame point -> image pixel, or None when it is behind the camera."""
        if not self.calibrated:
            return None
        camera = self.R.T @ (np.asarray(point, dtype=np.float64) - self.T)
        if camera[2] <= 0.05:
            return None
        uv, _ = cv2.projectPoints(camera.reshape(1, 1, 3), np.zeros(3), np.zeros(3), self.K, self.dist)
        u, v = uv.reshape(2)
        return (int(round(u)), int(round(v))) if abs(u) < 1e5 and abs(v) < 1e5 else None

    @staticmethod
    def _text(img, text, org, colour, scale, thick):
        """Text on a dark box, kept inside the image: readable when the page shows the frame scaled down."""
        font = cv2.FONT_HERSHEY_SIMPLEX
        (w, h), base = cv2.getTextSize(text, font, scale, thick)
        pad = max(3, int(4 * scale))
        x = int(min(max(org[0], 0), img.shape[1] - w - 2 * pad))
        y = int(min(max(org[1], h + 2 * pad), img.shape[0] - base - pad))
        cv2.rectangle(img, (x, y - h - pad), (x + w + 2 * pad, y + base + pad // 2), (20, 20, 20), -1)
        cv2.putText(img, text, (x + pad, y), font, scale, colour, thick, cv2.LINE_AA)
        return h + base + 2 * pad

    def draw(self, image, states):
        debug = image if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        debug = debug.copy()
        k = max(0.6, debug.shape[1] / 1280.0)      # font scale for the frame size; the page shows it ~0.4x
        if self.calibrated and self.envelope[0] > 0 and self.envelope[1] > 0:
            # Flight area at the pads (grey) and at the top of the flight (yellow).
            for z, colour in ((0.0, (150, 150, 150)), (self.envelope_z_max, (0, 220, 220))):
                corners = [self.pixel((sx * self.envelope[0], sy * self.envelope[1], z + self.marker_height))
                           for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
                if all(corner is not None for corner in corners):
                    cv2.polylines(debug, [np.array(corners, dtype=np.int32).reshape(-1, 1, 2)], True, colour, 1)
        for drone_id, track in self.tracks.items():
            # Arrow toward the nose: check it against the real drone before using vision yaw.
            if track.locked and track.yaw is not None and drone_id in self.last_seen:
                x, y, z = self.last_seen[drone_id]
                tail = self.pixel((x, y, z + self.marker_height))
                tip = self.pixel((x + 0.15 * math.cos(track.yaw), y + 0.15 * math.sin(track.yaw),
                                  z + self.marker_height))
                if tail is not None and tip is not None:
                    cv2.arrowedLine(debug, tail, tip, (255, 120, 0), 2, cv2.LINE_AA, tipLength=0.3)
        for marker_id, quad in self.last_corners:
            points = np.asarray(quad).reshape(4, 2).astype(int)
            drone_id = self.by_marker.get(marker_id)
            good = drone_id is not None and states.get(drone_id, {}).get('valid')
            colour = (0, 220, 0) if good else (0, 200, 255) if marker_id in self.floor else (0, 0, 255)
            cv2.polylines(debug, [points.reshape(-1, 1, 2)], True, colour, 2)
            label = drone_id or (f'floor {marker_id}' if marker_id in self.floor else f'id {marker_id}')
            # Drone tags carry only their name: the coordinates are in the top-centre table, and long labels
            # beside two nearby drones overlap.
            scale = (0.9 if drone_id else 0.7) * k
            self._text(debug, label, (int(points[:, 0].max()) + int(8 * k), int(points[:, 1].min())),
                       colour, scale, 2)
        # Coordinate table, top centre ( clear of the corner floor tags ): one line per drone.
        rows = []
        for drone_id in sorted(self.tracks):
            s = states.get(drone_id, {})
            p = s.get('p') if s.get('valid') else None
            status = 'OK' if s.get('valid') else 'LOST'
            text = ('%s  x %+.2f  y %+.2f  z %.2f m  %s' % (drone_id, p[0], p[1], p[2], status) if p is not None
                    else '%s  ----  %s' % (drone_id, status))
            rows.append((text, (0, 220, 0) if p is not None else (0, 0, 255)))
        y = int(4 * k)
        for text, colour in rows:
            (w, _), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.7 * k, 2)
            y += self._text(debug, text, ((debug.shape[1] - w) // 2, y + int(24 * k)), colour, 0.7 * k, 2)
        y0 = self._text(debug, self.phase(states), (8, int(36 * k)), (255, 255, 255), 0.9 * k, 2)
        if self.block_reason:
            self._text(debug, self.block_reason[:90], (8, int(36 * k) + y0 + int(6 * k)), (80, 80, 255), 0.6 * k, 2)
        return debug


def image_to_array(msg):
    """sensor_msgs/Image -> BGR or grey uint8 array, without cv_bridge."""
    encoding = msg.encoding.lower()
    data = np.frombuffer(msg.data, dtype=np.uint8)
    rows = data.reshape(msg.height, -1)[:, :msg.step] if msg.step else data.reshape(msg.height, -1)
    if encoding in ('mono8', '8uc1'):
        return np.ascontiguousarray(rows[:, :msg.width])
    if encoding in ('bgr8', '8uc3', 'rgb8'):
        image = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return np.ascontiguousarray(image[:, :, ::-1] if encoding == 'rgb8' else image)
    if encoding in ('bgra8', 'rgba8'):
        image = rows[:, :msg.width * 4].reshape(msg.height, msg.width, 4)
        return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR if encoding == 'bgra8' else cv2.COLOR_RGBA2BGR)
    if encoding in ('yuv422_yuy2', 'yuyv', 'yuv422'):
        image = rows[:, :msg.width * 2].reshape(msg.height, msg.width, 2)
        return cv2.cvtColor(image, cv2.COLOR_YUV2BGR_YUY2 if encoding != 'yuv422' else cv2.COLOR_YUV2BGR_UYVY)
    raise ValueError('Unsupported image encoding: ' + msg.encoding)


# --------------------------------------------------------------------------
# ROS node
# --------------------------------------------------------------------------
import rclpy                                                       # noqa: E402
from rclpy.node import Node                                        # noqa: E402
from rclpy.time import Time                                        # noqa: E402
from rcl_interfaces.msg import ParameterDescriptor                 # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy  # noqa: E402
from sensor_msgs.msg import Image, CameraInfo, CompressedImage     # noqa: E402
from std_msgs.msg import String                                    # noqa: E402
from std_srvs.srv import Trigger, SetBool                          # noqa: E402
from drona_interfaces.msg import SwarmState                        # noqa: E402
from .core import IDS                                              # noqa: E402
from .common import now, timestamp, new_state                      # noqa: E402

DEFAULTS = {
    'mode': 'aruco',
    # --- camera input ---
    'image_topic': '/camera/image_raw',
    'image_transport': 'raw',        # 'compressed': JPEG on image_topic + '/compressed' ( Airlink camera page )
    'camera_info_topic': '/camera/camera_info',
    'capture_source': '',            # OpenCV device index or stream URL; empty = image_topic
    'capture_width': 0, 'capture_height': 0, 'capture_fps': 0.0,
    'capture_fourcc': 'MJPG',        # set before the size; the Lenovo FHD WC needs it for 30 fps at 720p
    'capture_autofocus': False, 'capture_focus': 0,
    'capture_exposure': 0,           # 0 = automatic; > 0 = fixed, V4L2 units of 0.1 ms
    'assumed_latency_s': 0.06,       # used when a frame has no trustworthy time stamp
    'max_stamp_age_s': 0.5,
    'camera_matrix': [0.0],          # 9 values, row-major; used until CameraInfo arrives
    'distortion': [0.0],
    'camera_resolution': [0, 0],     # width, height camera_matrix was calibrated at; [0, 0] = not checked
    'camera_R': [0.0], 'camera_T': [0.0],
    # --- markers ---
    'aruco_dictionary': 'DICT_4X4_50',
    'marker_size_m': 0.05,
    'drone_marker_ids': [0, 1, 2, 3],
    'marker_height_m': 0.03,         # marker centre above the drone body origin
    'marker_yaw_offset_deg': 0.0,    # marker x-axis relative to the drone nose
    'image_gamma': 2.2,              # encoding of the camera image; 1.0 = brightness proportional to light
    'floor_marker_ids': [-1],        # [-1] = no floor calibration
    'floor_marker_xyz': [0.0],       # x, y, z per floor marker centre
    'calibration_frames': 20, 'max_reprojection_px': 4.0,
    'arena_x': [-1.5, 1.5], 'arena_y': [-1.5, 1.5], 'arena_z': [-0.1, 3.05],
    # --- camera coverage check ---
    'envelope_x': 0.0, 'envelope_y': 0.0,   # half-widths of the flight area; 0 = no check
    'envelope_z_max': 1.5,           # highest drone body height in the flight
    'min_marker_px': 22.0,
    'coverage_policy': 'block',      # 'block', 'warn' or 'off'
    # --- rgbd_relay mode ---
    'depth_topic': '/camera/depth/image_raw',
    'optical_frame': 'overhead_rgbd_optical_frame',
    'relay_sync_slop_s': 0.02,
}
DEFAULTS.update(TRACK_DEFAULTS)
SENSOR_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=3, reliability=ReliabilityPolicy.BEST_EFFORT)
# Camera frames: newest only. A backlog of 3 frames at ~80 ms processing each made states 0.2 s stale on arrival.
LATEST_FRAME_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def read_parameters(node, defaults):
    """Declare every default and return the values cast to the default's type,
    so `2` in the YAML file is accepted where `2.0` is expected."""
    any_type = ParameterDescriptor(dynamic_typing=True)
    values = {}
    for key, default in defaults.items():
        node.declare_parameter(key, default, any_type)
        value = node.get_parameter(key).value
        if isinstance(default, bool):
            value = bool(value)
        elif isinstance(default, int):
            value = int(value)
        elif isinstance(default, float):
            value = float(value)
        elif isinstance(default, list):
            items = [value] if isinstance(value, (str, bytes)) or not hasattr(value, '__iter__') else value
            value = [type(default[0])(item) for item in items]
        else:
            value = str(value)
        values[key] = value
    return values


class PositioningAdapter(Node):
    def __init__(self):
        super().__init__('positioning_adapter')
        cv2.setNumThreads(1)  # avoid CPU oversubscription and stale frames in a shared container
        self.p = read_parameters(self, DEFAULTS)
        self.mode = self.p['mode']
        self.forced_dropout = False
        if self.mode == 'aruco':
            self.setup_aruco()
        elif self.mode == 'rgbd_relay':
            self.setup_relay()
        else:
            raise ValueError("mode must be 'aruco' or 'rgbd_relay'")

    # ====================== aruco mode ======================
    def setup_aruco(self):
        p = self.p
        marker_ids = [int(v) for v in p['drone_marker_ids']]
        if len(marker_ids) != len(IDS):
            raise ValueError(f'drone_marker_ids needs {len(IDS)} ids, one per drone')
        floor_ids = [int(v) for v in p['floor_marker_ids'] if int(v) >= 0]
        xyz = [float(v) for v in p['floor_marker_xyz']]
        floor_points = [xyz[i:i + 3] for i in range(0, len(xyz) - 2, 3)] if floor_ids else []
        self.engine = ArucoLocalizer(
            IDS, marker_ids, p['marker_size_m'], p['aruco_dictionary'],
            marker_height=p['marker_height_m'],
            marker_yaw_offset=math.radians(p['marker_yaw_offset_deg']),
            bounds=(tuple(p['arena_x']), tuple(p['arena_y']), tuple(p['arena_z'])),
            floor_ids=floor_ids, floor_points=floor_points,
            calibration_frames=p['calibration_frames'],
            max_reprojection_px=p['max_reprojection_px'],
            track={key: p[key] for key in TRACK_DEFAULTS},
            envelope=(p['envelope_x'], p['envelope_y']), envelope_z_max=p['envelope_z_max'],
            min_marker_px=p['min_marker_px'], coverage_policy=p['coverage_policy'], image_gamma=p['image_gamma'])
        resolution = tuple(p['camera_resolution']) if len(p['camera_resolution']) == 2 else (0, 0)
        if len(p['camera_matrix']) == 9:
            self.engine.set_intrinsics(p['camera_matrix'],
                                       p['distortion'] if len(p['distortion']) >= 4 else np.zeros(5),
                                       size=resolution)
        if len(p['camera_R']) == 9 and len(p['camera_T']) == 3 and not floor_ids:
            self.engine.set_extrinsics(p['camera_R'], p['camera_T'])
        self.lock = threading.Lock()
        self.last_image = None
        self.debug_due = 0.0
        self.capture_info = None
        self.coverage_logged = None
        self.state_pub = self.create_publisher(SwarmState, '/swarm/estimated_state', 10)
        self.status_pub = self.create_publisher(String, '/vision/localization_status', 10)
        self.yaw_pub = self.create_publisher(String, '/vision/drone_yaw', 10)
        self.debug_pub = self.create_publisher(Image, '/vision/debug/image', SENSOR_QOS)
        self.create_service(Trigger, '/vision/reset_ids', self.on_reset)
        self.create_service(SetBool, '/sim/set_vision_dropout', self.on_dropout)
        self.create_subscription(CameraInfo, p['camera_info_topic'], self.on_info, SENSOR_QOS)
        self.capture = None
        if str(p['capture_source']).strip():
            self.start_capture(str(p['capture_source']).strip())
        elif str(p['image_transport']) == 'compressed':
            self.create_subscription(CompressedImage, p['image_topic'] + '/compressed', self.on_jpeg,
                                     LATEST_FRAME_QOS)
        else:
            self.create_subscription(Image, p['image_topic'], self.on_image, LATEST_FRAME_QOS)
        self.create_timer(0.02, self.publish_state)
        self.get_logger().info('ArUco positioning: waiting for a calibrated camera and all %d markers'
                               % len(IDS))

    def on_info(self, msg):
        if self.engine.K is not None and len(self.p['camera_matrix']) == 9:
            return                      # intrinsics given in the config file take priority
        K = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        if K[0, 0] > 0 and K[1, 1] > 0:
            with self.lock:
                self.engine.set_intrinsics(K, np.asarray(msg.d) if len(msg.d) else np.zeros(5),
                                           size=(msg.width, msg.height))

    def capture_time(self, stamp, t):
        if stamp is not None and 0.0 <= t - stamp <= self.p['max_stamp_age_s']:
            return stamp
        return None  # never re-date delayed, future, or unstamped ROS frames

    def on_jpeg(self, msg):
        self.frames_in = getattr(self, 'frames_in', 0) + 1
        t = now(self)
        image = cv2.imdecode(np.frombuffer(bytes(msg.data), dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        if image is None:
            self.engine.reason = 'camera JPEG could not be decoded'
            return
        stamp = self.capture_time(timestamp(msg.header.stamp), t)
        if stamp is None:
            self.engine.reason = 'stale, future, or missing camera timestamp'
            return
        self.handle_frame(image, stamp)

    def on_image(self, msg):
        self.frames_in = getattr(self, 'frames_in', 0) + 1
        t = now(self)
        try:
            image = image_to_array(msg)
        except (ValueError, cv2.error) as exc:
            self.engine.reason = str(exc)
            return
        stamp = self.capture_time(timestamp(msg.header.stamp), t)
        if stamp is None:
            self.engine.reason = 'stale, future, or missing camera timestamp'
            return
        self.handle_frame(image, stamp)

    def handle_frame(self, image, capture_t):
        with self.lock:
            if not self.forced_dropout:
                started = time.perf_counter()
                try:
                    self.engine.process(image, capture_t)
                except cv2.error as exc:
                    self.engine.reason = 'OpenCV: ' + str(exc)
                done = time.perf_counter()
                self.process_ms = 1000.0 * (done - started)
                self.frame_times = [x for x in getattr(self, 'frame_times', []) if done - x <= 2.0] + [done]
                self.processed_fps = (len(self.frame_times) - 1) / max(1e-6, self.frame_times[-1] - self.frame_times[0])
                self.frame_lag_ms = 1000.0 * (now(self) - capture_t)
            self.last_image = image

    def start_capture(self, source):
        self.capture_source = source
        try:        # a missing camera is retried every two seconds: keep OpenCV's own warnings out of the log
            cv2.utils.logging.setLogLevel(cv2.utils.logging.LOG_LEVEL_ERROR)
        except Exception:                                   # noqa: BLE001  (older builds have no such switch)
            pass
        self.open_capture()
        threading.Thread(target=self.capture_loop, daemon=True).start()

    def open_capture(self):
        """Open (or reopen) the camera. A camera that is missing or delivers the
        wrong size blocks every drone and is retried; it never stops the node."""
        p = self.p
        if self.capture is not None:
            self.capture.release()
            self.capture = None
        try:
            capture, info = open_camera(
                self.capture_source, p['capture_width'], p['capture_height'], p['capture_fps'],
                p['capture_fourcc'], p['capture_autofocus'], p['capture_focus'], p['capture_exposure'])
        except RuntimeError as exc:
            reason = f'{exc}: is it plugged in and passed to the container (--device)?'
            if self.engine.block_reason != reason:
                self.get_logger().error(reason + ' Retrying every two seconds.')
            with self.lock:
                self.engine.block(reason)
            return False
        self.get_logger().info('Camera %s: %dx%d, format %s, %.0f fps reported' % (
            info['source'], info['width'], info['height'], info['fourcc'], info['fps_reported']))
        wanted = (p['capture_width'], p['capture_height'])
        reason = None
        if wanted[0] and wanted[1] and (info['width'], info['height']) != wanted:
            # The intrinsics belong to the requested size, so positions would be wrong.
            reason = ('camera delivers %dx%d but %dx%d was requested'
                      % (info['width'], info['height'], wanted[0], wanted[1]))
            self.get_logger().error(reason + '; no drone will be reported valid')
        with self.lock:
            self.engine.block(reason)
            self.capture, self.capture_info = capture, info
        return True

    def capture_loop(self):
        failures, frames, window = 0, 0, time.monotonic()
        while rclpy.ok():
            if self.capture is None:
                time.sleep(2.0)
                self.open_capture()
                continue
            ok, frame = self.capture.read()
            if not ok or frame is None:
                failures += 1
                with self.lock:
                    self.engine.reason = 'camera read failed'
                time.sleep(0.05)
                if failures % 40 == 0:                  # about every two seconds: try to reopen
                    self.open_capture()
                continue
            failures = 0
            self.handle_frame(frame, now(self) - self.p['assumed_latency_s'])
            frames += 1
            elapsed = time.monotonic() - window
            if elapsed >= 2.0:
                measured = frames / elapsed
                self.capture_info['fps_measured'] = measured
                wanted = self.p['capture_fps']
                if wanted and measured < 0.6 * wanted and not self.capture_info.get('slow_warned'):
                    self.capture_info['slow_warned'] = True
                    self.get_logger().warn(
                        'Camera delivers %.0f fps, %.0f requested (format %s). On a USB webcam this usually '
                        'means MJPG was not accepted.' % (measured, wanted, self.capture_info['fourcc']))
                frames, window = 0, time.monotonic()

    def on_reset(self, request, response):
        with self.lock:
            self.engine.reset()
        response.success = True
        response.message = 'Tracks cleared; each drone must be seen again before it is valid.'
        return response

    def on_dropout(self, request, response):
        self.forced_dropout = bool(request.data)
        response.success = True
        response.message = f'forced_dropout={self.forced_dropout}'
        return response

    def publish_state(self):
        t = now(self)
        with self.lock:
            states = self.engine.states(t)
            phase = self.engine.phase(states)
            yaws = self.engine.yaws(t)
            summary = {
                'phase': phase, 'ids_locked': all(tr.locked for tr in self.engine.tracks.values()),
                'last_capture_ts': self.engine.last_capture,
                'rejected_frames': self.engine.rejected_frames, 'reason': self.engine.reason,
                'calibration_error_px': self.engine.calibration_error,
                'process_ms': round(getattr(self, 'process_ms', 0.0), 1),
                'processed_fps': round(getattr(self, 'processed_fps', 0.0), 1),
                'frame_lag_ms': round(getattr(self, 'frame_lag_ms', 0.0), 0),
                'frames_in': getattr(self, 'frames_in', 0),
                'tracks': {d: {'status': s['status'], 'time_since_update': s['age'],
                               'confidence': s['confidence']} for d, s in states.items()}}
            if self.engine.block_reason:
                summary['reason'] = self.engine.block_reason
            elif phase in ('LOST', 'DEGRADED') and self.engine.last_capture is not None:
                # Every drone lost at once with nothing rejected is a late picture, not a hidden tag.
                since = t - self.engine.last_capture
                if since > self.p['ok_timeout_s']:
                    summary['reason'] = ('no camera frame for %.2f s (limit %.2f s): the camera, or the '
                                         'simulator, is not delivering frames fast enough'
                                         % (since, self.p['lost_timeout_s']))
            coverage = self.engine.coverage
            if coverage is not None:
                summary['coverage'] = coverage
            if self.capture_info is not None:
                summary['camera'] = {k: v for k, v in self.capture_info.items() if k != 'slow_warned'}
            image = self.last_image
            draw = (image is not None and t >= self.debug_due and
                    self.debug_pub.get_subscription_count() > 0)
            debug = self.engine.draw(image, states) if draw else None
        if coverage is not None and coverage is not self.coverage_logged:
            self.coverage_logged = coverage
            log = self.get_logger().info if coverage['ok'] and not coverage['warnings'] else self.get_logger().warn
            if not coverage['ok'] and self.p['coverage_policy'] == 'block':
                log = self.get_logger().error
            log('Camera coverage (marker fully in view):\n  ' + '\n  '.join(format_coverage(coverage)))
        self.state_pub.publish(new_state(self, states, frame='map'))
        self.status_pub.publish(String(data=json.dumps(summary, allow_nan=False)))
        if yaws:
            self.yaw_pub.publish(String(data=json.dumps(yaws)))
        if debug is not None:
            self.debug_due = t + 0.1
            if debug.shape[1] > 960:
                # The page shows the overlay at about 0.4x: a half-size picture is a quarter of the 2.7 MB
                # BGR frame through DDS and through the page's JPEG stream.
                debug = cv2.resize(debug, (debug.shape[1] // 2, debug.shape[0] // 2), interpolation=cv2.INTER_AREA)
            message = Image()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = 'overhead_camera'
            message.height, message.width = debug.shape[:2]
            message.encoding, message.is_bigendian = 'bgr8', 0
            message.step = debug.shape[1] * 3
            message.data = array.array('B', debug.tobytes())
            self.debug_pub.publish(message)

    # ====================== rgbd_relay mode ======================
    def setup_relay(self):
        p = self.p
        self.frame = p['optical_frame']
        self.depth = None
        self.rgb_pub = self.create_publisher(Image, '/arena/rgbd/image', SENSOR_QOS)
        self.depth_pub = self.create_publisher(Image, '/arena/rgbd/depth_image', SENSOR_QOS)
        self.info_pub = self.create_publisher(CameraInfo, '/arena/rgbd/camera_info', SENSOR_QOS)
        self.create_subscription(Image, p['image_topic'], self.relay_rgb, SENSOR_QOS)
        self.create_subscription(Image, p['depth_topic'], self.relay_depth, SENSOR_QOS)
        self.create_subscription(CameraInfo, p['camera_info_topic'], self.relay_info, SENSOR_QOS)
        self.get_logger().info('RGB-D relay: %s + %s -> /arena/rgbd/*' % (p['image_topic'], p['depth_topic']))

    def relay_stamp(self, msg, t):
        stamp = timestamp(msg.header.stamp)
        return stamp if 0.0 <= t - stamp <= self.p['max_stamp_age_s'] else None

    def relay_depth(self, msg):
        self.depth = (msg, now(self))

    def relay_rgb(self, msg):
        t = now(self)
        if self.depth is None:
            return
        depth, depth_arrival = self.depth
        rgb_stamp, depth_stamp = self.relay_stamp(msg, t), self.relay_stamp(depth, t)
        if rgb_stamp is not None and depth_stamp is not None:
            skew = abs(rgb_stamp - depth_stamp)
        else:
            skew = abs(t - depth_arrival)          # camera clock unusable: pair by arrival
        if skew > self.p['relay_sync_slop_s']:
            return
        # The existing nodes need one identical capture stamp on both images.
        if rgb_stamp is None:
            msg.header.stamp = Time(seconds=t - self.p['assumed_latency_s']).to_msg()
        depth.header.stamp = msg.header.stamp
        msg.header.frame_id = depth.header.frame_id = self.frame
        self.rgb_pub.publish(msg)
        self.depth_pub.publish(depth)
        self.depth = None

    def relay_info(self, msg):
        msg.header.frame_id = self.frame
        if self.relay_stamp(msg, now(self)) is None:
            msg.header.stamp = self.get_clock().now().to_msg()
        self.info_pub.publish(msg)


def main():
    rclpy.init()
    node = PositioningAdapter()
    try:
        rclpy.spin(node)
    finally:
        if getattr(node, 'capture', None) is not None:
            node.capture.release()
        node.destroy_node()
        rclpy.shutdown()


def _load_config(path):
    import yaml
    if not path:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('drona_swarm'), 'config', 'hardware.yaml')
    with open(os.path.expanduser(path)) as handle:
        return yaml.safe_load(handle) or {}, path


def markers_main(argv=None):
    """Write printable ArUco tags for the drones (and floor markers) in hardware.yaml."""
    parser = argparse.ArgumentParser(description=markers_main.__doc__)
    parser.add_argument('--config', default='', help='hardware.yaml (default: the installed one)')
    parser.add_argument('--out', default='aruco_markers', help='output folder')
    parser.add_argument('--size-mm', type=float, default=0.0, help='black square side; default marker_size_m')
    parser.add_argument('--margin-mm', type=float, default=0.0,
                        help='white border on every side; default 20%% of the tag side')
    parser.add_argument('--dpi', type=int, default=300)
    args = parser.parse_args(argv)
    cfg, path = _load_config(args.config)
    positioning = cfg.get('positioning') or {}
    dictionary = positioning.get('aruco_dictionary', 'DICT_4X4_50')
    size_mm = args.size_mm or 1000.0 * float(positioning.get('marker_size_m', 0.05))
    margin_mm = args.margin_mm if args.margin_mm > 0 else AUTO_BORDER_RATIO * size_mm
    if margin_mm < MIN_BORDER_RATIO * size_mm:
        print(f'WARNING: a {margin_mm:.0f} mm white border is thin for a {size_mm:.0f} mm tag; below '
              f'{MIN_BORDER_RATIO * size_mm:.0f} mm the detector starts to miss tags on a dark drone body.')
    os.makedirs(args.out, exist_ok=True)
    jobs = [(int(d.get('marker_id', i)), f'd{i + 1}') for i, d in enumerate(cfg.get('drones') or [])]
    jobs += [(int(i), 'floor') for i in positioning.get('floor_marker_ids') or [] if int(i) >= 0]
    if not jobs:
        raise SystemExit(f'{path}: no drones listed')
    for marker_id, name in jobs:
        label = f'{name}  id {marker_id}  {size_mm:.0f} mm  {dictionary}'
        sheet = make_marker_sheet(dictionary, marker_id, size_mm, margin_mm, args.dpi, label)
        target = os.path.join(args.out, f'{name}_id{marker_id}_{size_mm:.0f}mm.png')
        cv2.imwrite(target, sheet)
        print(f'{target}  ({sheet.shape[1]}x{sheet.shape[0]} px)')
    print(f'Each sheet is {size_mm + 2 * margin_mm:.0f} mm wide: a {size_mm:.0f} mm tag with a {margin_mm:.0f} mm '
          f'white border, which must stay on the drone with the tag.')
    print(f'Print at {args.dpi} dpi, 100% scale, on matte paper. Measure the black square with a ruler and '
          f'put that length in positioning.marker_size_m. Fix each tag flat on its drone, the same way round '
          f'on every drone, and set marker_yaw_offset_deg to match.')


def coverage_main(argv=None):
    """Print what the overhead camera sees at the pads and at flight height."""
    parser = argparse.ArgumentParser(description=coverage_main.__doc__)
    parser.add_argument('--config', default='', help='hardware.yaml (default: the installed one)')
    parser.add_argument('--camera-height', type=float, default=0.0,
                        help='plan with a camera looking straight down from this height [m] '
                             'instead of camera_R / camera_T')
    parser.add_argument('--long-side', choices=('x', 'y'), default='x',
                        help='map axis under the long side of the image (with --camera-height)')
    parser.add_argument('--resolution', type=int, nargs=2, metavar=('W', 'H'), default=None)
    parser.add_argument('--marker-mm', type=float, default=0.0)
    parser.add_argument('--xy-limit', type=float, nargs='+', default=None, metavar='M',
                        help='flight half-width: one value, or X and Y')
    parser.add_argument('--ceiling', type=float, default=0.0, help='highest drone height in the flight [m]')
    args = parser.parse_args(argv)
    cfg, path = _load_config(args.config)
    positioning, mission = cfg.get('positioning') or {}, cfg.get('mission') or {}
    size = tuple(args.resolution) if args.resolution else (
        int(positioning.get('capture_width') or 0) or 1280, int(positioning.get('capture_height') or 0) or 720)
    matrix = positioning.get('camera_matrix') or []
    if len(matrix) == 9 and not args.resolution:
        K, source = np.array(matrix, dtype=np.float64).reshape(3, 3), 'camera_matrix from the config'
        dist = np.array(positioning.get('distortion') or [0.0] * 5, dtype=np.float64)
        dist = dist if dist.size >= 4 else np.zeros(5)
    else:
        K, dist, source = nominal_c920(*size), np.zeros(5), 'nominal placeholder webcam values (not a calibration)'
    if args.camera_height > 0:
        R, T = downward_pose(args.camera_height, args.long_side)
        pose = f'straight down from {args.camera_height:.2f} m, long side along {args.long_side.upper()}'
    elif len(positioning.get('camera_R') or []) == 9 and len(positioning.get('camera_T') or []) == 3:
        R, T, pose = np.array(positioning['camera_R']).reshape(3, 3), np.array(positioning['camera_T']), \
            'camera_R / camera_T from the config'
    else:
        raise SystemExit('No camera pose: give --camera-height or set camera_R and camera_T')
    limit = float(mission.get('xy_limit', 1.26))
    if args.xy_limit:
        envelope = (args.xy_limit[0], args.xy_limit[-1])
    else:
        envelope = (float(positioning.get('envelope_x') or 0) or limit,
                    float(positioning.get('envelope_y') or 0) or limit)
    ceiling = args.ceiling or float(positioning.get('envelope_z_max', 1.5))
    marker = (args.marker_mm / 1000.0) or float(positioning.get('marker_size_m', 0.05))
    report = coverage_report(K, dist, R, T, size, marker, float(positioning.get('marker_height_m', 0.0)),
                             envelope, ceiling, float(positioning.get('min_marker_px', 22.0)))
    print(f'Config      {path}')
    print(f'Image       {size[0]}x{size[1]}, intrinsics: {source}')
    print(f'Camera      {pose}')
    print(f'Marker      {marker * 1000:.0f} mm')
    print(f'Flight area +-{envelope[0]:.2f} m in X, +-{envelope[1]:.2f} m in Y, up to {ceiling:.2f} m')
    print()
    print('\n'.join(format_coverage(report)))
    print()
    if report['ok']:
        print('The flight area is in view at every height.')
    else:
        print('Largest centred square in view at %.2f m: +-%.2f m. Make the flight smaller (mission.circle_radius, '
              'spacing_scale, altitude), raise the camera, or turn it so its long side lies along the line of pads.'
              % (ceiling, report['largest_square_at_top']))
    return 0 if report['ok'] else 1
