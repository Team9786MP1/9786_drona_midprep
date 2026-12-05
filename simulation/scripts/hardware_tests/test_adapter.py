"""Checks of positioning_adapter on rendered ArUco scenes (test only)."""
import math
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fakeros                                            # noqa: E402
from fakeros import CTX, call_service                     # noqa: E402

PKG, IFACES, CUSTOM = sys.argv[1], sys.argv[2], sys.argv[3]
fakeros.load_interfaces('drona_interfaces', IFACES)
fakeros.load_interfaces('custom_msgs', CUSTOM)
sys.path.insert(0, PKG)
fakeros.Logger.echo = False
from sensor_msgs.msg import Image, CameraInfo             # noqa: E402
from std_msgs.msg import String                           # noqa: E402
from drona_interfaces.msg import SwarmState               # noqa: E402
from drona_swarm import positioning_adapter as pa         # noqa: E402
from drona_swarm.common import state_dict                 # noqa: E402
from drona_swarm.core import IDS                          # noqa: E402

failed = 0
print(f'OpenCV {cv2.__version__}, ArUco API: {"ArucoDetector" if hasattr(cv2.aruco, "ArucoDetector") else "legacy"}')


def check(condition, text):
    global failed
    print(f"  {'PASS' if condition else 'FAIL'}  {text}")
    failed += not condition


# ---- a synthetic overhead camera: 1280x720, 3.0 m above the floor, slightly tilted ----
W, H = 1280, 720
K = np.array([[900., 0., 640.], [0., 900., 360.], [0., 0., 1.]])
DIST = np.zeros(5)
R_NOMINAL = np.array([[0., -1., 0.], [-1., 0., 0.], [0., 0., -1.]])       # same as the simulation
tilt, _ = cv2.Rodrigues(np.array([math.radians(3.0), math.radians(-2.0), math.radians(5.0)]))
R_TRUE = tilt @ R_NOMINAL
T_TRUE = np.array([0.10, -0.05, 3.0])
SIZE = 0.09
DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def marker_image(marker_id, pixels=200):
    if hasattr(cv2.aruco, 'generateImageMarker'):
        code = cv2.aruco.generateImageMarker(DICTIONARY, marker_id, pixels)
    else:
        code = cv2.aruco.drawMarker(DICTIONARY, marker_id, pixels)
    return cv2.copyMakeBorder(code, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)   # white quiet zone


def render(markers, noise=4.0, seed=0):
    """markers: list of (id, centre xyz in map, yaw). Marker x-axis points along yaw."""
    rng = np.random.default_rng(seed)
    frame = np.full((H, W), 120, np.uint8)
    for marker_id, centre, yaw in markers:
        tile = marker_image(marker_id)
        full = SIZE * tile.shape[0] / 200.0
        h = full / 2
        c, s = math.cos(yaw), math.sin(yaw)
        # tile corners (top-left, top-right, bottom-right, bottom-left) in the map; marker y is "up" in the tile
        corners = [np.array(centre) + np.array([c * x - s * y, s * x + c * y, 0.]) for x, y in
                   ((-h, h), (h, h), (h, -h), (-h, -h))]
        cam = [(R_TRUE.T @ (p - T_TRUE)) for p in corners]
        pixels = np.array([[K[0, 0] * p[0] / p[2] + K[0, 2], K[1, 1] * p[1] / p[2] + K[1, 2]] for p in cam], np.float32)
        n = tile.shape[0]
        source = np.array([[0, 0], [n - 1, 0], [n - 1, n - 1], [0, n - 1]], np.float32)
        M = cv2.getPerspectiveTransform(source, pixels)
        warped = cv2.warpPerspective(tile, M, (W, H), flags=cv2.INTER_AREA, borderValue=0)
        mask = cv2.warpPerspective(np.full_like(tile, 255), M, (W, H), flags=cv2.INTER_NEAREST)
        frame[mask > 0] = warped[mask > 0]
    frame = cv2.GaussianBlur(frame, (3, 3), 0.6)
    return np.clip(frame.astype(np.float32) + rng.normal(0, noise, frame.shape), 0, 255).astype(np.uint8)


MARKER_IDS = [0, 1, 2, 3]
HEIGHT = 0.03


def scene(t, moving=True):
    """Four drones; the marker sits HEIGHT above each body origin."""
    out, truth = [], {}
    for i, d in enumerate(IDS):
        # The camera sees about +-0.6 m along map X and +-1.3 m along map Y at these heights.
        x = 0.25 * math.sin(0.8 * t + i) if moving else 0.1 * i
        y = -0.75 + 0.5 * i + (0.04 * t if moving else 0.0)
        z = 1.0 + 0.1 * i + (0.05 * t if moving else 0.0)
        yaw = math.radians(20 * i - 30)
        truth[d] = ((x, y, z), (0.20 * math.cos(0.8 * t + i), 0.04, 0.05) if moving else (0., 0., 0.), yaw)
        out.append((MARKER_IDS[i], (x, y, z + HEIGHT), yaw))
    return out, truth


def localizer(**kwargs):
    engine = pa.ArucoLocalizer(IDS, MARKER_IDS, SIZE, marker_height=HEIGHT, **kwargs)
    engine.set_intrinsics(K, DIST)
    return engine


print('== known camera pose: accuracy over a 3 s flight at 30 Hz ==')
engine = localizer()
engine.set_extrinsics(R_TRUE, T_TRUE)
errors, verr, yerr, t = [], [], [], 0.0
for k in range(90):
    t = k / 30.0
    markers, truth = scene(t)
    engine.process(render(markers, seed=k), t)
    if k >= 30:
        states = engine.states(t)
        yaws = engine.yaws(t)
        for d in IDS:
            p, v, yaw = truth[d]
            errors.append([states[d]['p'][i] - p[i] for i in range(3)])
            verr.append(math.dist(states[d]['v'], v))
            yerr.append(abs((yaws[d] - yaw + math.pi) % (2 * math.pi) - math.pi))
            if not states[d]['valid']:
                errors.append([9, 9, 9])
errors = np.array(errors)
check(len(errors) == 240 and np.abs(errors[:, :2]).max() < 0.03,
      f'all four drones valid; horizontal error max {np.abs(errors[:, :2]).max()*100:.1f} cm, RMS {np.sqrt((errors[:, :2]**2).mean())*100:.1f} cm')
check(np.abs(errors[:, 2]).max() < 0.08, f'height error max {np.abs(errors[:, 2]).max()*100:.1f} cm, RMS {np.sqrt((errors[:, 2]**2).mean())*100:.1f} cm')
check(max(verr) < 0.25, f'velocity error max {max(verr):.2f} m/s, mean {sum(verr)/len(verr):.2f} m/s')
check(max(yerr) < math.radians(3), f'marker yaw error max {math.degrees(max(yerr)):.1f} deg')
final = engine.states(t)
check(engine.phase(final) == 'TRACKING', f'phase is TRACKING ({engine.phase(final)})')

print('== fail-closed behaviour ==')
check(not engine.states(t + 0.25)[IDS[0]]['valid'] and engine.states(t + 0.15)[IDS[0]]['valid'],
      'a drone not seen for more than 0.20 s is reported invalid (still valid at 0.15 s)')
notes = engine.process(render(scene(t)[0], seed=1), t - 0.5)
check(notes == ['frame older than the previous one'], 'a frame older than the previous one is dropped')
t += 1 / 30
markers, truth = scene(t)
markers.append((MARKER_IDS[1], (-0.45, 1.15, 0.6), 0.0))           # a second marker with d2's id
notes = engine.process(render(markers, seed=2), t)
check(any('seen 2 times' in n for n in notes) and engine.tracks[IDS[1]].updated_t < t and
      engine.tracks[IDS[0]].updated_t == t, 'an id seen twice in one frame is ignored; the other drones still update')
t += 1 / 30
markers, truth = scene(t)
markers[2] = (MARKER_IDS[2], (markers[2][1][0], markers[2][1][1], markers[2][1][2] - 0.5), 0.0)   # 0.5 m jump
notes = engine.process(render(markers, seed=3), t)
check(any('outlier rejected' in n for n in notes), f'a 0.5 m jump in one frame is rejected as an outlier ({notes})')
t += 1 / 30
markers, truth = scene(t)
small = localizer(bounds=((-0.6, 0.6), (-0.4, 0.4), (-0.1, 3.05)))
small.set_extrinsics(R_TRUE, T_TRUE)
notes = small.process(render(markers, seed=4), t)
check(sum('outside the arena' in n for n in notes) == 2 and not small.tracks[IDS[0]].pending and len(small.tracks[IDS[1]].pending) == 1,
      'measurements outside the arena limits are rejected (two of four here)')
engine.process(render(markers, seed=4), t)
for k in range(12):                                                # the jumped drone stays at the new place
    t += 1 / 30
    markers, truth = scene(t)
    markers[2] = (MARKER_IDS[2], (markers[2][1][0], markers[2][1][1], markers[2][1][2] - 0.5), 0.0)
    engine.process(render(markers, seed=10 + k), t)
state = engine.states(t)[IDS[2]]
check(state['valid'] and abs(state['p'][2] - (truth[IDS[2]][0][2] - 0.5)) < 0.06,
      'if the drone really is at the new place the track is dropped and re-locked there')
try:
    pa.ArucoLocalizer(IDS, [0, 1, 1, 3], SIZE)
    check(False, 'duplicate drone marker ids are refused')
except ValueError:
    check(True, 'duplicate drone marker ids are refused at start-up')

print('== camera pose solved from four floor markers ==')
floor_ids = [10, 11, 12, 13]
floor_points = [(-0.7, -1.0, 0.0), (0.7, -1.0, 0.0), (0.7, 1.0, 0.0), (-0.7, 1.0, 0.0)]
engine = localizer(floor_ids=floor_ids, floor_points=floor_points, calibration_frames=10)
floor = [(i, p, 0.3) for i, p in zip(floor_ids, floor_points)]
markers, truth = scene(0.0, moving=False)
check('calibrating' in engine.process(render(markers + floor[:3], seed=5), 0.0)[0],
      'no pose is produced while a floor marker is missing')
t = 0.0
for k in range(40):
    t = (k + 1) / 30.0
    engine.process(render(markers + floor, seed=20 + k), t)
check(engine.calibrated and np.linalg.norm(engine.T - T_TRUE) < 0.03,
      f'camera position solved within {np.linalg.norm(engine.T - T_TRUE)*100:.1f} cm '
      f'(reprojection {engine.calibration_error:.2f} px)')
states = engine.states(t)
worst = max(math.dist(states[d]['p'], truth[d][0]) for d in IDS)
check(all(states[d]['valid'] for d in IDS) and worst < 0.05, f'drones located within {worst*100:.1f} cm using the solved pose')

print('== ROS node, aruco mode ==')
CTX.reset()
CTX.params = {'positioning_adapter': {
    'mode': 'aruco', 'image_topic': '/cam/image', 'camera_info_topic': '/cam/info', 'marker_size_m': SIZE,
    'marker_height_m': HEIGHT, 'drone_marker_ids': MARKER_IDS, 'camera_R': [float(v) for v in R_TRUE.reshape(-1)],
    'camera_T': [float(v) for v in T_TRUE], 'capture_source': '', 'calibration_frames': 20,
    'image_gamma': 1.0}}                                  # these test pictures are drawn without gamma encoding
node = pa.PositioningAdapter()
out = {}
rig = fakeros.Node('listener')
rig.create_subscription(SwarmState, '/swarm/estimated_state', lambda m: out.__setitem__('state', m), 10)
rig.create_subscription(String, '/vision/localization_status', lambda m: out.__setitem__('status', m), 10)
rig.create_subscription(String, '/vision/drone_yaw', lambda m: out.__setitem__('yaw', m), 10)
rig.create_subscription(Image, '/vision/debug/image', lambda m: out.__setitem__('debug', m), 10)
image_pub = rig.create_publisher(Image, '/cam/image', 10)
info_pub = rig.create_publisher(CameraInfo, '/cam/info', 10)
CTX.run(0.1)
check(not any(s.valid for s in out['state'].drones) and len(out['state'].drones) == len(IDS),
      'before any image: all drones published, all invalid')
info = CameraInfo(height=H, width=W, k=[float(v) for v in K.reshape(-1)], d=[0.0] * 5)
info_pub.publish(info)


def publish(frame, encoding='mono8', stamp_offset=-0.04):
    msg = Image()
    msg.header.stamp = fakeros.TimeObj(nanoseconds=CTX.ns + int(stamp_offset * 1e9)).to_msg()
    msg.height, msg.width, msg.encoding = frame.shape[0], frame.shape[1], encoding
    msg.step = frame.shape[1] * (1 if frame.ndim == 2 else 3)
    msg.data = frame.tobytes()
    image_pub.publish(msg)


t0 = CTX.t
for k in range(30):
    markers, truth = scene(CTX.t - t0 - 0.04)
    frame = render(markers, seed=100 + k)
    if k % 3 == 1:
        publish(cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR), 'bgr8')
    elif k % 3 == 2:
        publish(cv2.cvtColor(frame, cv2.COLOR_GRAY2RGB), 'rgb8')
    else:
        publish(frame)
    CTX.run(1 / 30)
states = state_dict(out['state'])
markers, truth = scene(CTX.t - t0)
worst = max(math.dist(states[d]['p'], truth[d][0]) for d in IDS)
check(all(states[d]['valid'] for d in IDS) and worst < 0.06,
      f'mono8, bgr8 and rgb8 images -> /swarm/estimated_state valid for all, within {worst*100:.1f} cm of the moving truth')
import json                                               # noqa: E402
status = json.loads(out['status'].data)
check(status['phase'] in ('TRACKING', 'DEGRADED') and status['ids_locked'], f"status topic reports {status['phase']}")
check(set(json.loads(out['yaw'].data)) == set(IDS), '/vision/drone_yaw carries a yaw for every drone')
check('debug' in out and out['debug'].encoding == 'bgr8' and len(out['debug'].data) == H * W * 3,
      'annotated debug image is published for the dashboard')
answer = call_service('/sim/set_vision_dropout', data=True)
for k in range(12):
    publish(render(scene(CTX.t - t0 - 0.04)[0], seed=200 + k))
    CTX.run(1 / 30)
check(answer.success and not any(s.valid for s in out['state'].drones), 'forced vision dropout -> every drone invalid within 0.4 s')
call_service('/sim/set_vision_dropout', data=False)
call_service('/vision/reset_ids')
for k in range(8):
    publish(render(scene(CTX.t - t0 - 0.04)[0], seed=300 + k))
    CTX.run(1 / 30)
check(all(s.valid for s in out['state'].drones), 'after the dropout ends and a reset, the drones lock again')
publish(render(scene(CTX.t - t0)[0], seed=400), stamp_offset=-50.0)        # camera clock far off
CTX.run(0.02)
check(all(s.valid for s in out['state'].drones), 'a frame with an unusable time stamp is still used (arrival time minus assumed latency)')

print('== ROS node, rgbd_relay mode ==')
CTX.reset()
CTX.params = {'positioning_adapter': {'mode': 'rgbd_relay', 'image_topic': '/cam/rgb', 'depth_topic': '/cam/depth',
                                      'camera_info_topic': '/cam/info'}}
node = pa.PositioningAdapter()
got = {}
rig = fakeros.Node('listener')
for name, kind in (('image', Image), ('depth_image', Image), ('camera_info', CameraInfo)):
    rig.create_subscription(kind, f'/arena/rgbd/{name}', lambda m, n=name: got.setdefault(n, []).append(m), 10)
rgb_pub, depth_pub = rig.create_publisher(Image, '/cam/rgb', 10), rig.create_publisher(Image, '/cam/depth', 10)
info_pub = rig.create_publisher(CameraInfo, '/cam/info', 10)
for k in range(5):
    stamp = fakeros.TimeObj(nanoseconds=CTX.ns - 30_000_000).to_msg()
    depth = Image(height=2, width=2, encoding='32FC1', step=8, data=bytes(16))
    depth.header.stamp, depth.header.frame_id = fakeros.TimeObj(nanoseconds=CTX.ns - 25_000_000).to_msg(), 'cam_depth'
    rgb = Image(height=2, width=2, encoding='bgr8', step=6, data=bytes(12))
    rgb.header.stamp, rgb.header.frame_id = stamp, 'cam_color'
    depth_pub.publish(depth)
    rgb_pub.publish(rgb)
    info_pub.publish(CameraInfo(height=2, width=2))
    CTX.run(1 / 30)
pairs = list(zip(got.get('image', []), got.get('depth_image', [])))
check(len(pairs) == 5 and all(a.header.stamp.sec == b.header.stamp.sec and a.header.stamp.nanosec == b.header.stamp.nanosec and
                              a.header.frame_id == b.header.frame_id == 'overhead_rgbd_optical_frame' for a, b in pairs),
      'colour and depth are republished with one identical stamp and the expected optical frame')
check(len(got.get('camera_info', [])) == 5 and got['camera_info'][0].header.frame_id == 'overhead_rgbd_optical_frame',
      'camera info is republished in the expected frame')
depth = Image(height=2, width=2, encoding='32FC1', step=8, data=bytes(16))
depth.header.stamp = fakeros.TimeObj(nanoseconds=CTX.ns - 200_000_000).to_msg()
rgb = Image(height=2, width=2, encoding='bgr8', step=6, data=bytes(12))
rgb.header.stamp = fakeros.TimeObj(nanoseconds=CTX.ns - 30_000_000).to_msg()
depth_pub.publish(depth)
rgb_pub.publish(rgb)
check(len(got['image']) == 5, 'a colour/depth pair 170 ms apart is not relayed')


print('== camera coverage ==')
K920 = pa.nominal_c920(1280, 720)
Rx, Tx = pa.downward_pose(3.0, 'x')
expected = {0.0: (2.10, 1.18), 1.0: (1.39, 0.78), 1.3: (1.18, 0.66)}        # table in the CV handover
worst = 0.0
for z, (ex, ey) in expected.items():
    outline = pa.footprint(K920, np.zeros(5), Rx, Tx, (1280, 720), z)
    gx = pa._largest(lambda a: pa.rectangle_fits(outline, a, 0.0))
    gy = pa._largest(lambda a: pa.rectangle_fits(outline, 0.0, a))
    worst = max(worst, abs(gx - ex), abs(gy - ey))
check(worst < 0.03, f'webcam ( placeholder lens ) 3 m up, long side along X: visible half-widths match the handover table within {worst*100:.1f} cm')
Ry, Ty = pa.downward_pose(3.0, 'y')
outline = pa.footprint(K920, np.zeros(5), Ry, Ty, (1280, 720), 1.0)
check(abs(pa._largest(lambda a: pa.rectangle_fits(outline, 0.0, a)) - 1.39) < 0.03 and
      abs(pa._largest(lambda a: pa.rectangle_fits(outline, a, 0.0)) - 0.78) < 0.03, 'long side along Y swaps the two')
report = pa.coverage_report(K920, np.zeros(5), Rx, Tx, (1280, 720), 0.08, 0.03, (1.26, 1.26), 1.5)
check(not report['ok'] and len(report['problems']) >= 2 and report['levels'][0]['fits'] is False,
      'a +-1.26 m square does not fit under one webcam ( placeholder lens ) at 3 m (not even at the pads in Y)')
print('    ' + '\n    '.join(pa.format_coverage(report)))
small = pa.coverage_report(K920, np.zeros(5), Rx, Tx, (1280, 720), 0.08, 0.03, (0.9, 0.45), 1.5)
check(small['ok'] and all(level['fits'] for level in small['levels']), 'a +-0.9 m by +-0.45 m area up to 1.5 m does fit')
check(abs(report['levels'][0]['marker_px'] - 907 * 0.08 / 2.97) < 0.5 and not report['warnings'],
      f"an 80 mm tag is {report['levels'][0]['marker_px']:.0f} px wide on the pads")
tiny = pa.coverage_report(K920, np.zeros(5), Rx, Tx, (1280, 720), 0.05, 0.03, (0.0, 0.0), 1.5)
check(tiny['ok'] and tiny['warnings'] and 'only 15 px' in tiny['warnings'][0], f"a 50 mm tag is flagged as too small: {tiny['warnings'][0][:60]}...")
tilted = pa.footprint(K920, np.zeros(5), np.array([[1., 0, 0], [0, 0, 1], [0, -1, 0]]), Tx, (1280, 720), 1.0)
check(tilted is None, 'a camera that is not looking down gives no footprint (check skipped, not a crash)')

print('== coverage policy and resolution guard in the localizer ==')
def make(envelope, policy='block', size=None):
    e = pa.ArucoLocalizer(IDS, MARKER_IDS, SIZE, marker_height=HEIGHT, envelope=envelope, envelope_z_max=1.2,
                          coverage_policy=policy)
    e.set_intrinsics(K, DIST, size=size)
    e.set_extrinsics(R_TRUE, T_TRUE)
    return e
markers, truth = scene(0.0, moving=False)
for name, envelope, policy, want_valid, want_phase in (
        ('flight area inside the view', (0.35, 0.9), 'block', True, 'TRACKING'),
        ('flight area outside the view, policy block', (1.26, 1.26), 'block', False, 'BLOCKED'),
        ('flight area outside the view, policy warn', (1.26, 1.26), 'warn', True, 'TRACKING')):
    e = make(envelope, policy)
    for k in range(8):
        e.process(render(markers, seed=500 + k), k / 30)
    states = e.states(7 / 30)
    check(all(s['valid'] for s in states.values()) == want_valid and e.phase(states) == want_phase and
          e.coverage is not None and e.coverage['ok'] == (envelope[0] < 1),
          f"{name}: valid={want_valid}, phase {e.phase(states)}")
    if policy == 'block' and not want_valid:
        check('camera does not cover the flight area' in e.block_reason, f'reason given: {e.block_reason[:70]}...')
        debug = e.draw(render(markers, seed=1), states)
        check(debug.shape == (H, W, 3), 'debug image still drawn while blocked')
e = make((0.0, 0.0), size=(1920, 1080))
notes = e.process(render(markers, seed=1), 0.0)
check('1280x720 but the camera calibration is for 1920x1080' in notes[0] and not e.states(0.0)[IDS[0]]['valid'],
      f'a frame of the wrong resolution is refused: {notes[0]}')
e = make((0.0, 0.0), size=(1280, 720))
for k in range(8):
    e.process(render(markers, seed=600 + k), k / 30)
check(all(s['valid'] for s in e.states(7 / 30).values()), 'a frame of the calibrated resolution is used')

print('== heading from a tag whose top edge faces the nose ==')
e = pa.ArucoLocalizer(IDS, MARKER_IDS, SIZE, marker_height=HEIGHT, marker_yaw_offset=math.radians(90))
e.set_intrinsics(K, DIST)
e.set_extrinsics(R_TRUE, T_TRUE)
for k in range(8):
    e.process(render(markers, seed=700 + k), k / 30)
yaws = e.yaws(7 / 30)
worst = max(abs((yaws[d] - (truth[d][2] + math.pi / 2) + math.pi) % (2 * math.pi) - math.pi) for d in IDS)
check(worst < math.radians(3), f'marker_yaw_offset_deg 90 reports the direction of the tag\'s top edge (error {math.degrees(worst):.1f} deg)')
tail, tip = e.pixel((0.0, 0.0, 1.0)), e.pixel((0.15, 0.0, 1.0))
check(tail is not None and tip is not None and math.dist(tail, tip) > 30 and e.pixel((0, 0, 5.0)) is None,
      'map points project into the image for the heading arrow; a point behind the camera gives none')

print('== small tags with a narrow white border ==')
def small_tag(px, ratio, trial, rng, gamma=1.0):
    """A tag `px` wide with a white border of ratio*px on a dark surface, at a random angle.
    gamma > 1 encodes the picture the way a camera or a renderer does, after the blur."""
    aruco = cv2.aruco
    code = aruco.DICT_4X4_50
    D = aruco.getPredefinedDictionary(code) if hasattr(aruco, 'getPredefinedDictionary') else aruco.Dictionary_get(code)
    big = 8
    side = px * big
    m = int(round(ratio * side))
    bits = (aruco.generateImageMarker(D, trial % 4, side) if hasattr(aruco, 'generateImageMarker') else aruco.drawMarker(D, trial % 4, side))
    sheet = np.full((side + 2 * m, side + 2 * m), 235, np.uint8)
    sheet[m:m + side, m:m + side] = np.where(bits > 0, 235, 20)
    canvas = np.full((160 * big, 160 * big), 60 if trial % 2 else 110, np.uint8)
    h = sheet.shape[0] / 2
    M = cv2.getRotationMatrix2D((h, h), rng.uniform(0, 360), 1.0)
    M[:, 2] += rng.uniform(70, 90, 2) * big - h
    cv2.warpAffine(sheet, M, canvas.shape[::-1], dst=canvas, flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_TRANSPARENT)
    img = cv2.GaussianBlur(cv2.resize(canvas.astype(np.float32), (160, 160), interpolation=cv2.INTER_AREA), (0, 0), 0.7)
    if gamma != 1.0:
        img = 255.0 * np.power(np.clip(img, 0, 255) / 255.0, 1.0 / gamma)
    return np.clip(img + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)

def size_errors(detect, sizes=(22, 25, 30, 40), ratios=(0.15, 0.20), trials=12, gamma=1.0):
    rng, errors, missed = np.random.default_rng(5), [], 0
    for px in sizes:
        for ratio in ratios:
            for trial in range(trials):
                corners, ids = detect(small_tag(px, ratio, trial, rng, gamma))
                found = [] if ids is None else [int(v) for v in np.asarray(ids).reshape(-1)]
                if trial % 4 not in found:
                    missed += 1
                    continue
                f = np.asarray(corners[found.index(trial % 4)]).reshape(4, 2)
                errors.append(100 * (np.mean([np.linalg.norm(f[k] - f[(k + 1) % 4]) for k in range(4)]) - px) / px)
    return np.array(errors), missed

errors, missed = size_errors(pa.make_detector('DICT_4X4_50'))
check(missed == 0 and abs(errors.mean()) < 0.6 and np.abs(errors).max() < 1.5,
      f'tags 22 to 40 px wide with a 15 to 20% border: size read within {np.abs(errors).max():.1f}% (mean {errors.mean():+.2f}%), none missed')
if not hasattr(cv2.aruco, 'ArucoDetector'):
    stock = cv2.aruco.DetectorParameters_create()
    stock.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    D46 = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
    old, _ = size_errors(lambda g: cv2.aruco.detectMarkers(g, D46, parameters=stock)[:2])
    check(np.abs(old).max() > 10, f"(why: OpenCV {cv2.__version__}'s own sub-pixel step is up to {np.abs(old).max():.0f}% wrong on the same images, "
                                  f'which is {np.abs(old).max() * 0.03:.1f} m of height from 3 m)')
encoded, missed = size_errors(pa.make_detector('DICT_4X4_50', gamma=2.2), gamma=2.2)
naive, _ = size_errors(pa.make_detector('DICT_4X4_50'), gamma=2.2)
check(missed <= 3 and abs(encoded.mean()) < 0.6 and np.abs(encoded).max() < 1.5 and naive.mean() < -0.8,
      f'the same tags in a gamma-encoded picture (camera, Gazebo): within {np.abs(encoded).max():.1f}% (mean {encoded.mean():+.2f}%) with image_gamma 2.2, '
      f'{missed} of {len(encoded) + missed} not found; {naive.mean():+.1f}% on average if the encoding is ignored ({abs(naive.mean()) * 3:.0f} cm of height from 3 m)')
flat = np.full((60, 60), 128, np.uint8)
check(pa.refine_quad_edges(flat, [[20, 20], [40, 20], [40, 40], [20, 40]]) is None,
      'no edge to find: the edge fit declines and the corner search is used instead')

print('== Lenovo FHD WC capture settings ==')
class FakeCapture:
    opened, size, log = True, None, []
    def __init__(self, device, backend=None):
        self.device, self.backend, self.props = device, backend, {}
        FakeCapture.log = [('open', device, backend)]
    def isOpened(self): return FakeCapture.opened
    def set(self, prop, value):
        FakeCapture.log.append((prop, value)); self.props[prop] = value; return True
    def get(self, prop):
        if FakeCapture.size and prop == cv2.CAP_PROP_FRAME_WIDTH: return FakeCapture.size[0]
        if FakeCapture.size and prop == cv2.CAP_PROP_FRAME_HEIGHT: return FakeCapture.size[1]
        return self.props.get(prop, 0)
    def read(self): return False, None
    def release(self): pass
capture, info = pa.open_camera('0', 1280, 720, 30.0, 'MJPG', False, 0, 0, factory=FakeCapture)
order = [entry[0] for entry in FakeCapture.log]
check(FakeCapture.log[0] == ('open', 0, cv2.CAP_V4L2), 'device index is opened with the V4L2 backend')
check(order.index(cv2.CAP_PROP_FOURCC) < order.index(cv2.CAP_PROP_FRAME_WIDTH) < order.index(cv2.CAP_PROP_FPS),
      'pixel format is set before the size and the frame rate')
props = dict(FakeCapture.log[1:])
check(props[cv2.CAP_PROP_FOURCC] == cv2.VideoWriter_fourcc(*'MJPG') and info['fourcc'] == 'MJPG', 'format is MJPG')
check(props[cv2.CAP_PROP_AUTOFOCUS] == 0.0 and props[cv2.CAP_PROP_FOCUS] == 0.0 and cv2.CAP_PROP_EXPOSURE not in props,
      'autofocus off, focus fixed, exposure left automatic by default')
check((info['width'], info['height']) == (1280, 720), 'the delivered size is reported')
pa.open_camera('/dev/video2', 1280, 720, 30.0, 'MJPG', False, 0, 80, factory=FakeCapture)
props = dict(FakeCapture.log[1:])
check(FakeCapture.log[0] == ('open', '/dev/video2', cv2.CAP_V4L2) and props[cv2.CAP_PROP_AUTO_EXPOSURE] == 1.0 and
      props[cv2.CAP_PROP_EXPOSURE] == 80.0, 'a /dev path works too; capture_exposure 80 switches to manual exposure')
pa.open_camera('rtsp://camera/stream', 1280, 720, 30.0, 'MJPG', False, 0, 0, factory=FakeCapture)
check(FakeCapture.log == [('open', 'rtsp://camera/stream', None)], 'a stream URL is opened as it is, with no device settings')
FakeCapture.opened = False
try:
    pa.open_camera('5', factory=FakeCapture); check(False, 'a camera that cannot be opened raises an error')
except RuntimeError as exc:
    check("'5'" in str(exc), f'a camera that cannot be opened raises a clear error: {exc}')
FakeCapture.opened = True
try:
    pa.open_camera('0', fourcc='MJPEG', factory=FakeCapture); check(False, 'bad format refused')
except ValueError:
    check(True, 'a pixel format that is not four characters is refused')

real_capture = cv2.VideoCapture
cv2.VideoCapture = FakeCapture
FakeCapture.size = (640, 480)                       # the camera ignored the requested size
CTX.reset()
CTX_PARAMS_C920 = {'capture_source': '0', 'capture_width': 1280, 'capture_height': 720,
                   'capture_fps': 30.0, 'marker_size_m': SIZE, 'drone_marker_ids': MARKER_IDS,
                   'camera_matrix': [float(v) for v in K.reshape(-1)],
                   'camera_R': [float(v) for v in R_TRUE.reshape(-1)], 'camera_T': [float(v) for v in T_TRUE]}
CTX.params = {'positioning_adapter': dict(CTX_PARAMS_C920)}
CTX.ok = False                                       # the capture thread exits at once
node = pa.PositioningAdapter()
check(node.engine.block_reason == 'camera delivers 640x480 but 1280x720 was requested' and
      node.capture_info['fourcc'] == 'MJPG', f'node blocks when the camera ignores the size: {node.engine.block_reason}')
out = {}
fakeros.Node('listener').create_subscription(String, '/vision/localization_status', lambda m: out.__setitem__('status', m), 10)
CTX.run(0.05)
status = json.loads(out['status'].data)
check(status['phase'] == 'BLOCKED' and status['camera']['width'] == 640 and 'requested' in status['reason'],
      'status topic shows BLOCKED, the reason and the camera settings')
FakeCapture.size = None
FakeCapture.opened = False                          # camera not plugged in / not passed to the container
CTX.reset()
CTX.params = {'positioning_adapter': dict(CTX_PARAMS_C920)}
CTX.ok = False
node = pa.PositioningAdapter()
check(node.capture is None and "Cannot open camera '0'" in node.engine.block_reason and '--device' in node.engine.block_reason,
      f'a missing camera does not stop the node; it reports: {node.engine.block_reason}')
out = {}
fakeros.Node('listener').create_subscription(SwarmState, '/swarm/estimated_state', lambda m: out.__setitem__('state', m), 10)
CTX.run(0.05)
check('state' in out and not any(d.valid for d in out['state'].drones), 'while the camera is missing every drone is published invalid')
FakeCapture.opened = True
check(node.open_capture() and node.engine.block_reason is None and node.capture_info['width'] == 1280,
      'when the camera appears the retry opens it and the block is lifted')
cv2.VideoCapture = real_capture
CTX.ok = True

print('== printable tags and the two command-line tools ==')
sheet = pa.make_marker_sheet('DICT_4X4_50', 2, 80.0, margin_mm=15.0, dpi=300, label='d3  id 2  80 mm')
side = round(80 / 25.4 * 300)
corners, ids = pa.make_detector('DICT_4X4_50')(sheet)
found = np.asarray(corners[0]).reshape(4, 2) if ids is not None and len(ids) == 1 else np.zeros((4, 2))
check(ids is not None and [int(v) for v in np.asarray(ids).reshape(-1)] == [2] and
      abs(np.linalg.norm(found[0] - found[1]) - side) < 2.5 and sheet.shape[1] == side + 2 * round(15 / 25.4 * 300),
      f'a generated sheet is detected as id 2 with a {side} px (80 mm at 300 dpi) square')
auto = pa.make_marker_sheet('DICT_4X4_50', 2, 80.0)
corners, ids = pa.make_detector('DICT_4X4_50')(auto)
check(auto.shape == (side + 2 * round(16 / 25.4 * 300),) * 2 and ids is not None and len(ids) == 1,
      'left to itself the white border is 20% of the tag side (16 mm for 80 mm), and the sheet is still detected')
import contextlib, io, tempfile, yaml                # noqa: E402
SHARE = sys.argv[4] if len(sys.argv) > 4 else None
if SHARE:
    with tempfile.TemporaryDirectory() as tmp:
        text = io.StringIO()
        with contextlib.redirect_stdout(text):
            pa.markers_main(['--config', SHARE + '/config/hardware.yaml', '--out', tmp + '/tags'])
        files = sorted(p.name for p in Path(tmp, 'tags').glob('*.png'))
        check(files == ['d1_id0_80mm.png', 'd2_id1_80mm.png', 'd3_id2_80mm.png', 'd4_id3_80mm.png'],
              f'aruco_markers writes one tag per drone from hardware.yaml: {files}')
        text = io.StringIO()
        with contextlib.redirect_stdout(text):
            pa.markers_main(['--config', SHARE + '/config/hardware.yaml', '--out', tmp + '/thin', '--margin-mm', '6'])
        check('WARNING: a 6 mm white border is thin for a 80 mm tag' in text.getvalue(), 'a white border under 15% of the tag side is warned about')
        text = io.StringIO()
        with contextlib.redirect_stdout(text):
            code = pa.coverage_main(['--config', SHARE + '/config/hardware.yaml'])
        check(code == 0 and 'in view at every height' in text.getvalue(),
              'camera_coverage on the shipped hardware.yaml (webcam at 3 m, 0.5 m ring at 0.9 m): the flight area fits')
        print('    ' + '\n    '.join(text.getvalue().strip().splitlines()))
        text = io.StringIO()
        with contextlib.redirect_stdout(text):
            code = pa.coverage_main(['--config', SHARE + '/config/hardware.yaml', '--xy-limit', '1.1', '0.96', '--ceiling', '1.45'])
        check(code == 1 and 'PROBLEM' in text.getvalue() and 'Largest centred square' in text.getvalue(),
              'the same camera with the simulation ring (0.76 m at 1.10 m altitude) is reported as not fitting')
        print('    ' + '\n    '.join(text.getvalue().strip().splitlines()[-4:]))
        text = io.StringIO()
        with contextlib.redirect_stdout(text):
            code = pa.coverage_main(['--config', SHARE + '/config/hardware.yaml', '--camera-height', '4.5',
                                     '--long-side', 'x', '--xy-limit', '1.0', '0.7', '--ceiling', '1.3'])
        check(code == 0 and 'in view at every height' in text.getvalue(), 'planning mode: 4.5 m camera, +-1.0 by +-0.7 m up to 1.3 m fits')

print(f"\n{'ALL ADAPTER CHECKS PASSED' if not failed else str(failed) + ' ADAPTER CHECK(S) FAILED'}")
sys.exit(1 if failed else 0)
