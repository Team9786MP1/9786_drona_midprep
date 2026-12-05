"""vision_mode:=whycon of the simulation, checked without Gazebo (test only).

Same method as test_sim_aruco.py: the generated world is read back, its WhyCon
rings are drawn by a small renderer of its own (camera pose from the SDF with
Gazebo's conventions), and the frames go to the real positioning_adapter node
with the parameters the launch file produces. Checks: launch parameters, the
rings in the world, identification on the pads, tracking through a flight with
close passes, a hidden drone, a ring that could belong to two drones, six
drones, and the dashboard switch. It does not check Gazebo's rendering.
"""
import importlib.util, json, math, os, sys, tempfile, xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fakeros                                            # noqa: E402
from fakeros import CTX, module                           # noqa: E402

PKG, IFACES, CUSTOM = sys.argv[1], sys.argv[2], sys.argv[3]
SHARE = sys.argv[4] if len(sys.argv) > 4 else PKG
fakeros.load_interfaces('drona_interfaces', IFACES)
fakeros.load_interfaces('custom_msgs', CUSTOM)
sys.path.insert(0, PKG)
fakeros.Logger.echo = False
os.environ['DRONA_NUM_DRONES'] = '4'

failed = 0


def check(condition, text):
    global failed
    print(f"  {'PASS' if condition else 'FAIL'}  {text}")
    failed += not condition


class Record:
    def __init__(self, *args, **kwargs): self.args, self.kwargs = args, kwargs


class LaunchConfiguration(Record):
    def perform(self, context): return context[self.args[0]]


def stub(name, **fixed):
    m = module(name)
    m.__getattr__ = lambda attr: fixed.get(attr) or type(attr, (Record,), {})
    return m


for name in ('launch', 'launch.actions', 'launch.conditions', 'launch.launch_description_sources',
             'launch_ros.actions', 'launch_ros.parameter_descriptions'):
    stub(name)
stub('launch.substitutions', LaunchConfiguration=LaunchConfiguration)
module('ament_index_python.packages').get_package_share_directory = lambda pkg: SHARE


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


from sensor_msgs.msg import Image                         # noqa: E402
from std_msgs.msg import String                           # noqa: E402
from drona_interfaces.msg import SwarmState               # noqa: E402
from drona_swarm import positioning_adapter as pa         # noqa: E402
from drona_swarm import world_builder as wb               # noqa: E402
from drona_swarm.common import state_dict                 # noqa: E402
from drona_swarm.core import IDS, line_layout             # noqa: E402
import yaml                                               # noqa: E402

CONFIG = yaml.safe_load((Path(SHARE) / 'config/hardware.yaml').read_text())
POS = CONFIG['positioning']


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
            shapes = {}
            for link in model.findall('link'):
                for visual in link.findall('visual'):
                    vname = visual.get('name')
                    if vname.startswith('whycon_'):
                        geo = visual.find('geometry')
                        shapes[vname.split('_')[1]] = {
                            'pose': [float(v) for v in visual.findtext('pose').split()],
                            'box': [float(v) for v in geo.findtext('box/size').split()] if geo.find('box') is not None else None,
                            'radius': float(geo.findtext('cylinder/radius')) if geo.find('cylinder') is not None else None,
                            'length': float(geo.findtext('cylinder/length')) if geo.find('cylinder') is not None else None,
                            'grey': float(visual.findtext('material/diffuse').split()[0])}
            drones[int(name.split('_')[1])] = {'pose': pose, 'shapes': shapes,
                                              'visuals': [v.get('name') for l in model.findall('link') for v in l.findall('visual')]}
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


def ring_picture(shapes, fine=0.0002, coarse=0.0008):
    """Top view of the plate, black disc and white centre, averaged down to 0.8 mm."""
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


def draw(camera, drones, poses=None, hidden=(), seed=0, scale=3):
    width, height = camera['size']
    K = camera['K']
    canvas = np.full((height * scale, width * scale), 105, np.float32)
    for number, drone in sorted(drones.items()):
        if number in hidden:
            continue
        x, y, z, _, _, yaw = (poses or {}).get(number, drone['pose'])
        body = rpy_matrix(0, 0, yaw)
        picture, half, top = ring_picture(drone['shapes'])
        m = picture.shape[0]
        source = np.float32([[-0.5, -0.5], [m - 0.5, -0.5], [m - 0.5, m - 0.5], [-0.5, m - 0.5]])
        target = []
        for mx, my in ((-half, -half), (-half, half), (half, half), (half, -half)):
            c = camera['R'].T @ (body @ np.array([mx, my, top]) + np.array([x, y, z]) - camera['T'])
            u, v = K[0, 0] * c[0] / c[2] + K[0, 2], K[1, 1] * c[1] / c[2] + K[1, 2]
            target.append((scale * (u + 0.5) - 0.5, scale * (v + 0.5) - 0.5))
        H = cv2.getPerspectiveTransform(source, np.float32(target))
        cv2.warpPerspective(picture, H, (width * scale, height * scale), dst=canvas, flags=cv2.INTER_LINEAR,
                            borderMode=cv2.BORDER_TRANSPARENT)
    image = cv2.resize(canvas, (width, height), interpolation=cv2.INTER_AREA)
    image = cv2.GaussianBlur(image, (0, 0), 0.6)
    image = 255.0 * np.power(np.clip(image, 0, 255) / 255.0, 1 / 2.2)
    noise = np.random.default_rng(seed).normal(0, 2.0, image.shape)
    return np.clip(image + noise, 0, 255).astype(np.uint8)


print('== the launch file in vision_mode:=whycon ==')
tmp = tempfile.mkdtemp()
os.environ['ROS_HOME'] = tmp
launch_file = load(Path(SHARE) / 'launch/indoor_rgbd.launch.py', 'indoor_rgbd_launch')
description = launch_file.generate_launch_description()
defaults = {a.args[0]: a.kwargs['default_value'] for a in description.args[0] if type(a).__name__ == 'DeclareLaunchArgument'}
actions = launch_file.setup(dict(defaults, vision_mode='whycon'))
include = [a for a in actions if type(a).__name__ == 'IncludeLaunchDescription'][0]
args = dict(include.kwargs['launch_arguments'])
nodes = {a.kwargs['executable']: a for a in actions if type(a).__name__ == 'Node'}
mission = CONFIG['mission']
adapter_params = nodes['positioning_adapter'].kwargs['parameters'][0]
check(args['vision_mode'] == 'whycon' and float(args['altitude']) == float(mission['altitude']) and
      float(args['spacing_scale']) == float(mission['spacing_scale']) and 'whycon' in args['world'],
      f"vision_mode:=whycon flies the flight of hardware.yaml (altitude {args['altitude']} m) in its own generated world")
check(adapter_params['mode'] == 'whycon' and adapter_params['use_sim_time'] is True and
      adapter_params['image_topic'] == wb.ARUCO_IMAGE_TOPIC and
      adapter_params['whycon_outer_m'] == float(POS['whycon_outer_m']) and adapter_params['whycon_inner_m'] == float(POS['whycon_inner_m']) and
      adapter_params['pad_spacing_scale'] == float(mission['spacing_scale']),
      f"adapter in whycon mode on the same camera topic; {POS['whycon_outer_m']*1000:.0f} mm rings; pads at spacing {mission['spacing_scale']}")
check(nodes['dashboard_server'].kwargs['parameters'][0]['image_topics'][0] == '/vision/debug/image',
      'the dashboard shows the ring view first, as for ArUco')
aruco_actions = launch_file.setup(dict(defaults, vision_mode='aruco'))
aruco_params = [a for a in aruco_actions if type(a).__name__ == 'Node' and a.kwargs['executable'] == 'positioning_adapter'][0].kwargs['parameters'][0]
same = {k for k in aruco_params if k not in ('mode',) and aruco_params[k] == adapter_params.get(k)}
check(aruco_params['mode'] == 'aruco' and {'camera_R', 'camera_T', 'camera_matrix', 'marker_height_m', 'envelope_x', 'envelope_y'} <= same,
      'switching marker changes only the marker: camera, pose, marker height and flight area are the same as for ArUco')
gazebo = load(Path(SHARE) / 'launch/gazebo.launch.py', 'gazebo_launch').generate_launch_description().args[0]
vision_arg = [a for a in gazebo if type(a).__name__ == 'DeclareLaunchArgument' and a.args[0] == 'vision_mode'][0]
check('whycon' in vision_arg.kwargs['choices'], 'gazebo.launch.py accepts vision_mode whycon')
try:
    launch_file.setup(dict(defaults, vision_mode='opencv', num_drones='6'))
    check(False, 'six drones with the colour tracker refused')
except RuntimeError as exc:
    check('whycon' in str(exc), 'six drones with the colour tracker are refused; the message names whycon too')

print('== the generated world ==')
world, drones, camera = read_world(args['world'])
check(sorted(drones) == [1, 2, 3, 4] and camera is not None, 'world parses: four drones and the overhead webcam')
outer, inner = float(POS['whycon_outer_m']), float(POS['whycon_inner_m'])
check(all(set(d['shapes']) == {'plate', 'ring', 'centre'} and not any(v.startswith('aruco_') or v.startswith('plutox_id') for v in d['visuals'])
          and abs(d['shapes']['ring']['radius'] - outer / 2) < 1e-9 and abs(d['shapes']['centre']['radius'] - inner / 2) < 1e-9
          for d in drones.values()),
      'every drone carries a WhyCon ring (white plate, black disc, white centre) instead of the colour disc; no tag')
ring = drones[1]['shapes']['ring']
check(abs(ring['pose'][2] + ring['length'] / 2 - wb.ARUCO_MARKER_HEIGHT) < 1e-9 and ring['grey'] < 0.1 and
      drones[1]['shapes']['centre']['grey'] > 0.9,
      f'black ring top at the same height as the ArUco tag ({wb.ARUCO_MARKER_HEIGHT*1000:.0f} mm), so marker_height_m is unchanged')
pads = [(round(d['pose'][0], 3), round(d['pose'][1], 3)) for _, d in sorted(drones.items())]
check(pads == [(round(p[0], 3), round(p[1], 3)) for p in line_layout(4, spacing_scale=float(mission['spacing_scale']))],
      f'drones stand on the pads the adapter identifies them by: {pads}')

print('== the real adapter on a drawing of that world ==')
CTX.reset()
CTX.params = {'positioning_adapter': {k: v for k, v in adapter_params.items() if k != 'use_sim_time'}}
node = pa.PositioningAdapter()
out = {}
rig = fakeros.Node('listener')
rig.create_subscription(SwarmState, '/swarm/estimated_state', lambda m: out.__setitem__('state', m), 10)
rig.create_subscription(String, '/vision/localization_status', lambda m: out.__setitem__('status', m), 10)
rig.create_subscription(String, '/vision/drone_yaw', lambda m: out.__setitem__('yaw', m), 10)
image_pub = rig.create_publisher(Image, wb.ARUCO_IMAGE_TOPIC, 10)
UP = launch_file.FLOOR_ALLOWANCE


def frame(poses, hidden=(), seed=0):
    picture = cv2.cvtColor(draw(camera, drones, poses, hidden, seed=seed), cv2.COLOR_GRAY2RGB)
    msg = Image()
    msg.header.stamp = fakeros.TimeObj(nanoseconds=CTX.ns - 30_000_000).to_msg()
    msg.height, msg.width, msg.encoding, msg.step = picture.shape[0], picture.shape[1], 'rgb8', picture.shape[1] * 3
    msg.data = picture.tobytes()
    image_pub.publish(msg)
    CTX.run(1 / 30)
    return state_dict(out['state']), json.loads(out['status'].data)


def error(states, poses):
    return {n: math.dist(states[f'd{n}']['p'], [poses[n][0], poses[n][1], poses[n][2] + UP]) for n in poses}


ground = {n: list(d['pose']) for n, d in drones.items()}
for k in range(10):
    states, status = frame(ground, seed=k)
err = error(states, ground)
check(all(states[d]['valid'] for d in IDS) and status['phase'] == 'TRACKING' and status['method'] == 'whycon' and max(err.values()) < 0.03,
      f'on the pads: every ring identified as the drone on that pad, TRACKING, within {max(err.values())*100:.1f} cm')
check('yaw' not in out, 'no heading is published (a ring has none)')
check(status['coverage']['ok'], 'coverage check passes for this camera, flight area and ring size')

# A flight: every drone climbs; d1 and d2 swap places, passing each other
# 0.55 m apart (just above the 0.50 m critical distance), while d3 and d4 climb
# to different heights. Continuous motion, peak about 0.4 m/s.
alt = float(mission['altitude'])
start = {n: list(p) for n, p in ground.items()}
goal = {1: [start[2][0], 0.0, alt], 2: [start[1][0], 0.0, alt], 3: [start[3][0], 0.0, alt + 0.2], 4: [start[4][0], 0.0, alt - 0.1]}
sec = 6.0
frames = int(sec * 30)
worst, swaps, last_states = 0.0, 0, None
for k in range(frames + 15):
    a = min(1.0, k / frames)
    s = 0.5 - 0.5 * math.cos(math.pi * a)
    poses = {}
    for n in ground:
        p = [start[n][i] + (goal[n][i] - start[n][i]) * s for i in range(3)]
        if n in (1, 2):
            p[1] += (0.275 if n == 1 else -0.275) * math.sin(math.pi * a)     # pass each other 0.55 m apart
        poses[n] = p + [0, 0, 0]
    states, status = frame(poses, seed=100 + k)
    err = error(states, poses)
    if all(states[d]['valid'] for d in IDS):
        worst = max(worst, max(err.values()))
    for n in poses:
        others = [m for m in poses if m != n and math.dist(states[f'd{n}']['p'][:2], poses[m][:2]) < 0.1]
        swaps += bool(others)
lost = [d for d in IDS if not states[d]['valid']]
check(not lost and swaps == 0 and worst < 0.05,
      f'{sec:.0f} s flight with d1 and d2 swapping places 0.55 m apart: no identity swap, every drone valid, within {worst*100:.1f} cm')
hover = {n: goal[n] + [0, 0, 0] for n in goal}

for k in range(15):                                  # d3's ring hidden for half a second
    states, status = frame(hover, hidden=(3,), seed=300 + k)
check(not states['d3']['valid'] and all(states[d]['valid'] for d in ('d1', 'd2', 'd4')),
      'd3 hidden: d3 reported invalid (the safety supervisor lands on that), the others stay valid')
for k in range(10):
    states, status = frame(hover, seed=400 + k)
err = error(states, hover)
check(states['d3']['valid'] and err[3] < 0.03, f'd3 seen again near where it was lost: valid again, {err[3]*100:.1f} cm')

pairs, ambiguous = pa.WhyconLocalizer._unique_pairs(np.array([[0.05, 0.08]]), 0.25)
check(pairs == [] and ambiguous == 1, 'two rings within the gate of one track: that track is not updated (fail closed)')
pairs, ambiguous = pa.WhyconLocalizer._unique_pairs(np.array([[0.05], [0.12]]), 0.25)
check(pairs == [] and ambiguous == 2, 'one ring within the gate of two tracks: neither track is updated')

call = fakeros.call_service('/vision/reset_ids')
for k in range(10):
    states, status = frame(hover, seed=600 + k)
check(call.success and not any(states[d]['valid'] for d in IDS) and status['phase'] == 'WAITING_STABLE_VISION',
      'after Reset vision IDs in the air nobody is re-identified: rings carry no id and no drone is on its pad')
node.destroy_node()

print('== height calibration on the pads ==')
check(abs(adapter_params['pad_height_m'] - (ground[1][2] + UP)) < 1e-9,
      f"the launch file tells the adapter what a drone on its pad reads ({adapter_params['pad_height_m']*100:.1f} cm)")
for bias in (1.0, 0.97, 1.03):   # the drawn ring 3 % smaller / larger than whycon_outer_m says
    shrunk = {n: dict(d, shapes={k: dict(v, radius=v['radius'] * bias if v.get('radius') else None)
                                 for k, v in d['shapes'].items()}) for n, d in drones.items()}
    eng = pa.WhyconLocalizer(list(IDS), [p[:2] for p in line_layout(4, spacing_scale=float(mission['spacing_scale']))],
                             outer, inner, marker_height=adapter_params['marker_height_m'], image_gamma=2.2,
                             pad_height=adapter_params['pad_height_m'])
    eng.set_intrinsics(camera['K'], np.zeros(5), size=camera['size'])
    eng.set_extrinsics(camera['R'], camera['T'])
    for k in range(12):
        eng.process(draw(camera, shrunk, ground, seed=700 + k), k / 30)
    st = eng.states(11 / 30)
    pad_err = max(abs(st[f'd{n}']['p'][2] - (ground[n][2] + UP)) for n in ground)
    aloft = {n: [ground[n][0], ground[n][1], alt, 0, 0, 0] for n in ground}
    for k in range(140):             # straight up to the flight height (3 s), then hover
        f_ = min(1.0, (k + 1) / 90)
        pose = {n: [ground[n][0], ground[n][1], ground[n][2] + f_ * (alt - ground[n][2]), 0, 0, 0] for n in ground}
        eng.process(draw(camera, shrunk, pose, seed=800 + k), (12 + k) / 30)
    st = eng.states((12 + 139) / 30)
    air_err = max(abs(st[f'd{n}']['p'][2] - (alt + UP)) for n in ground)
    check(all(s_['valid'] for s_ in st.values()) and pad_err < 0.015 and air_err < 0.02 and eng.flying,
          f'ring drawn {"at its configured size" if bias == 1 else "%.0f %% %s than whycon_outer_m (about %.0f cm of height error uncorrected)" % (abs(bias - 1) * 100, "smaller" if bias < 1 else "larger", abs(bias - 1) * 290)}: on the pads within {pad_err*100:.1f} cm '
          f'after the calibration (scale {eng.scale0:.3f}), at {alt:.2f} m within {air_err*100:.1f} cm')

print('== six drones, and the dashboard switch ==')
R = np.array(POS['camera_R'], float).reshape(3, 3)
six = wb.build_world(Path(SHARE) / 'worlds/indoor_rgbd_arena.sdf', 6, Path(tmp) / 'six.sdf', perspective=False,
                     aruco={'marker_type': 'whycon', 'whycon_outer': outer, 'whycon_inner': inner, 'marker_size': 0.08,
                            'camera_xyz': [0, 0, 3.3], 'camera_R': list(R.reshape(-1)),
                            'width': 1280, 'height': 720, 'focal': 907.0, 'spacing_scale': 0.8})
world6, drones6, camera6 = read_world(six)
ids6 = [f'd{i}' for i in range(1, 7)]
pads6 = [p[:2] for p in line_layout(6, spacing_scale=0.8)]
engine = pa.WhyconLocalizer(ids6, pads6, outer, inner, marker_height=wb.ARUCO_MARKER_HEIGHT, image_gamma=2.2)
engine.set_intrinsics(camera6['K'], np.zeros(5), size=(1280, 720))
engine.set_extrinsics(camera6['R'], camera6['T'])
for k in range(8):
    engine.process(draw(camera6, drones6, seed=k), k / 30)
states6 = engine.states(7 / 30)
worst = max(math.dist(states6[f'd{n}']['p'], drones6[n]['pose'][:3]) for n in drones6)
check(all(s['valid'] for s in states6.values()) and worst < 0.06,
      f'six drones (two rows of pads) under a 3.3 m camera: all identified on their pads, within {worst*100:.1f} cm')
# Other counts fly config/sim_swarm.yaml ( camera 5.35 m up, 200 mm rings, default ring per size ).
SWARM = yaml.safe_load((Path(SHARE) / 'config/sim_swarm.yaml').read_text())
for count in (6, 10):
    acts = launch_file.setup(dict(defaults, vision_mode='whycon', num_drones=str(count), perspective_camera='false'))
    inc = dict([a for a in acts if type(a).__name__ == 'IncludeLaunchDescription'][0].kwargs['launch_arguments'])
    prm = [a for a in acts if type(a).__name__ == 'Node' and a.kwargs.get('executable') == 'positioning_adapter'][0].kwargs['parameters'][0]
    worldN, dronesN, cameraN = read_world(inc['world'])
    idsN = [f'd{i}' for i in range(1, count + 1)]
    padsN = [p[:2] for p in line_layout(count, spacing_scale=float(SWARM['mission']['spacing_scale']))]
    eng = pa.WhyconLocalizer(idsN, padsN, prm['whycon_outer_m'], prm['whycon_inner_m'],
                             marker_height=wb.ARUCO_MARKER_HEIGHT, image_gamma=2.2)
    eng.set_intrinsics(cameraN['K'], np.zeros(5), size=(1280, 720))
    eng.set_extrinsics(cameraN['R'], cameraN['T'])
    for k in range(8):
        eng.process(draw(cameraN, dronesN, seed=40 + k), k / 30)
    st = eng.states(7 / 30)
    worst = max(math.dist(st[f'd{n}']['p'], dronesN[n]['pose'][:3]) for n in dronesN)
    check(float(inc['circle_radius']) <= 0 and prm['whycon_outer_m'] == SWARM['positioning']['whycon_outer_m'] and
          all(v['valid'] for v in st.values()) and worst < 0.06,
          f'{count} drones from the launch ( sim_swarm.yaml, camera {cameraN["T"][2]:.2f} m up ): '
          f'all identified on their pads, within {worst*100:.1f} cm')

try:
    wb.build_world(Path(SHARE) / 'worlds/indoor_rgbd_arena.sdf', 4, Path(tmp) / 'bad.sdf',
                   aruco={'marker_type': 'whycon', 'whycon_outer': 0.05, 'whycon_inner': 0.08, 'marker_size': 0.08,
                          'camera_xyz': [0, 0, 3], 'camera_R': list(R.reshape(-1)), 'width': 1280, 'height': 720, 'focal': 907.0})
    check(False, 'inner larger than outer refused')
except ValueError:
    check(True, 'a WhyCon centre larger than the ring is refused')

source = (Path(PKG) / 'drona_swarm/dashboard_server.py').read_text()
page = (Path(SHARE) / 'web/dashboard.html').read_text()
check("MARKER_MODES = ('aruco', 'whycon')" in source and "('truth', 'opencv') + MARKER_MODES" in source and
      'value="whycon"' in page and 'id="markerSwitch"' in page and 'data-marker="aruco"' in page and 'data-marker="whycon"' in page,
      'dashboard: WhyCon in the localization list and an ArUco / WhyCon switch')
check("simAction('restart')" in page.split('#markerSwitch button').__getitem__(-1) and 'window.confirm' in page,
      'the switch restarts the running simulation with the other marker, after a confirmation')
check("'vision'," in page and 'h.vision' in page and 'id="locErrRows"' in page,
      'the CSV export names the method (vision column); the page keeps a per-method localization-error table')

print(f"\n{'ALL SIMULATION WHYCON CHECKS PASSED' if not failed else str(failed) + ' SIMULATION WHYCON CHECK(S) FAILED'}")
sys.exit(1 if failed else 0)
