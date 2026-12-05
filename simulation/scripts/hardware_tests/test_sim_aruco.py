"""vision_mode:=aruco of the simulation, checked without Gazebo (test only).

The generated world is read back and drawn by a small renderer of its own
(camera pose taken from the SDF with Gazebo's conventions, tags drawn from the
boxes in the SDF), then given to the real positioning_adapter node with the
parameters the launch file produces. This checks geometry, tag orientation,
ids and parameters. It does not check Gazebo's rendering or lighting.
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


# ---- stand-ins for the launch system: every action just records its arguments ----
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
from drona_swarm.core import IDS                          # noqa: E402
import yaml                                               # noqa: E402

CONFIG = yaml.safe_load((Path(SHARE) / 'config/hardware.yaml').read_text())


# ---- reading the generated world back ----
def rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx                                    # SDF: fixed-axis roll, pitch, yaw


def read_world(path):
    world = ET.parse(path).getroot().find('world')
    drones, camera = {}, None
    for model in world.findall('model'):
        name = model.get('name')
        if name.startswith('drone_'):
            pose = [float(v) for v in model.findtext('pose').split()]
            boxes = []
            for link in model.findall('link'):
                for visual in link.findall('visual'):
                    if visual.get('name').startswith('aruco_'):
                        boxes.append((visual.get('name'), [float(v) for v in visual.findtext('pose').split()],
                                      [float(v) for v in visual.find('geometry/box/size').text.split()],
                                      float(visual.findtext('material/diffuse').split()[0])))
            drones[int(name.split('_')[1])] = {'pose': pose, 'boxes': boxes,
                                              'visuals': [v.get('name') for l in model.findall('link') for v in l.findall('visual')]}
        sensor = model.find("link/sensor[@type='camera']")
        if name == 'overhead_c920' and sensor is not None:
            pose = [float(v) for v in model.findtext('pose').split()]
            link = rpy_matrix(*pose[3:])
            # Gazebo camera: looks along link +X, +Y is left, +Z is up. Optical: x right, y down, z forward.
            R = np.column_stack((-link[:, 1], -link[:, 2], link[:, 0]))
            width, height = int(sensor.findtext('camera/image/width')), int(sensor.findtext('camera/image/height'))
            hfov = float(sensor.findtext('camera/horizontal_fov'))
            focal = width / (2 * math.tan(hfov / 2))
            camera = {'pose': pose, 'R': R, 'T': np.array(pose[:3]), 'size': (width, height), 'hfov': hfov,
                      'K': np.array([[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1]]),
                      'topic': sensor.findtext('topic'), 'info': sensor.findtext('camera/camera_info_topic'),
                      'rate': float(sensor.findtext('update_rate'))}
    return world, drones, camera


def tag_picture(boxes, fine=0.0002, coarse=0.0008):
    """Top view of one drone's tag boxes: exact rectangles at 0.2 mm, averaged down to 0.8 mm."""
    plate = max(boxes, key=lambda b: b[2][0])
    half = plate[2][0] / 2
    n = int(round(2 * half / fine))
    picture = np.zeros((n, n), np.float32)                      # row = +x of the model, column = +y
    for _, pose, size, grey in sorted(boxes, key=lambda b: b[1][2]):         # plate first, then what lies on it
        x0, x1 = (int(round((pose[0] + s * size[0] / 2 + half) / fine)) for s in (-1, 1))
        y0, y1 = (int(round((pose[1] + s * size[1] / 2 + half) / fine)) for s in (-1, 1))
        picture[x0:x1, y0:y1] = 255 * grey
    m = int(round(2 * half / coarse))
    return cv2.resize(picture, (m, m), interpolation=cv2.INTER_AREA), half, plate[1][2] + plate[2][2] / 2


def draw(camera, drones, poses=None, seed=0, scale=4):
    """The tags of every drone as the camera of the world sees them (floor and bodies left plain)."""
    width, height = camera['size']
    K = camera['K']
    canvas = np.full((height * scale, width * scale), 105, np.float32)       # floor
    for number, drone in sorted(drones.items()):
        x, y, z, _, _, yaw = (poses or {}).get(number, drone['pose'])
        body = rpy_matrix(0, 0, yaw)
        picture, half, top = tag_picture(drone['boxes'])
        m = picture.shape[0]
        # Picture corners (pixel centres are whole numbers, so the outer edges are at -0.5 and m-0.5).
        source = np.float32([[-0.5, -0.5], [m - 0.5, -0.5], [m - 0.5, m - 0.5], [-0.5, m - 0.5]])   # (column=y, row=x)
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
    image = 255.0 * np.power(np.clip(image, 0, 255) / 255.0, 1 / 2.2)      # Gazebo delivers gamma-encoded frames
    noise = np.random.default_rng(seed).normal(0, 2.0, image.shape)
    return np.clip(image + noise, 0, 255).astype(np.uint8)


print('== the launch file in vision_mode:=aruco ==')
tmp = tempfile.mkdtemp()
os.environ['ROS_HOME'] = tmp
launch_file = load(Path(SHARE) / 'launch/indoor_rgbd.launch.py', 'indoor_rgbd_launch')
description = launch_file.generate_launch_description()
defaults = {a.args[0]: a.kwargs['default_value'] for a in description.args[0] if type(a).__name__ == 'DeclareLaunchArgument'}
actions = launch_file.setup(dict(defaults, vision_mode='aruco'))
include = [a for a in actions if type(a).__name__ == 'IncludeLaunchDescription'][0]
args = dict(include.kwargs['launch_arguments'])
nodes = {a.kwargs['executable']: a for a in actions if type(a).__name__ == 'Node'}
mission = CONFIG['mission']
check(args['vision_mode'] == 'aruco' and float(args['altitude']) == float(mission['altitude']) and
      float(args['circle_radius']) == float(mission['circle_radius']) and float(args['spacing_scale']) == float(mission['spacing_scale']),
      f"the flight of hardware.yaml is passed on: altitude {args['altitude']}, ring {args['circle_radius']}, spacing {args['spacing_scale']}")
check('positioning_adapter' in nodes and 'dashboard_server' in nodes and
      nodes['dashboard_server'].kwargs['parameters'][0]['image_topics'][0] == '/vision/debug/image',
      'positioning_adapter is started; the dashboard shows the tag view first')
adapter_params = nodes['positioning_adapter'].kwargs['parameters'][0]
check(adapter_params['use_sim_time'] is True and adapter_params['capture_source'] == '' and
      adapter_params['image_topic'] == wb.ARUCO_IMAGE_TOPIC and adapter_params['marker_yaw_offset_deg'] == 90.0 and
      adapter_params['drone_marker_ids'] == [0, 1, 2, 3] and adapter_params['coverage_policy'] == 'block',
      'adapter: simulation time, image from the Gazebo camera topic, tag ids 0 to 3')
other = launch_file.setup(dict(defaults, vision_mode='truth'))
other_args = dict([a for a in other if type(a).__name__ == 'IncludeLaunchDescription'][0].kwargs['launch_arguments'])
check('positioning_adapter' not in [a.kwargs.get('executable') for a in other if type(a).__name__ == 'Node'] and
      'altitude' not in other_args and other_args['spacing_scale'] == '1.0' and 'aruco' not in other_args['world'],
      'other vision modes are unchanged: no adapter, default flight, no ArUco world')
try:
    launch_file.setup(dict(defaults, vision_mode='opencv', num_drones='6'))
    check(False, 'six drones with the colour tracker are refused')
except RuntimeError as exc:
    check('aruco or whycon' in str(exc), 'six drones with the colour tracker are still refused, with the marker modes named')

# The swarm size reaches positioning_adapter: it sizes core.IDS from DRONA_NUM_DRONES when it starts.
for mode in ('aruco', 'whycon'):
    for count in ('3', '6'):
        acts = launch_file.setup(dict(defaults, vision_mode=mode, num_drones=count, perspective_camera='false'))
        envs = [a for a in acts if type(a).__name__ == 'SetEnvironmentVariable' and a.args[0] == 'DRONA_NUM_DRONES']
        adapters = [a for a in acts if type(a).__name__ == 'Node' and a.kwargs.get('executable') == 'positioning_adapter']
        check(envs and adapters and envs[0].args[1] == count and acts.index(envs[0]) < acts.index(adapters[0]),
              f'{mode}, {count} drones: DRONA_NUM_DRONES={count} is set before positioning_adapter starts')

gazebo = load(Path(SHARE) / 'launch/gazebo.launch.py', 'gazebo_launch').generate_launch_description().args[0]
vision_arg = [a for a in gazebo if type(a).__name__ == 'DeclareLaunchArgument' and a.args[0] == 'vision_mode'][0]
mission_node = [a for a in gazebo if type(a).__name__ == 'Node' and a.kwargs.get('executable') == 'mission'][0]
mission_params = {k: v for d in mission_node.kwargs['parameters'] if isinstance(d, dict) for k, v in d.items()}
names = [a.args[0] for a in gazebo if type(a).__name__ == 'DeclareLaunchArgument']
check('aruco' in vision_arg.kwargs['choices'] and {'altitude', 'circle_radius'} <= set(mission_params) and
      {'altitude', 'circle_radius'} <= set(names) and
      [a.kwargs['default_value'] for a in gazebo if type(a).__name__ == 'DeclareLaunchArgument' and a.args[0] in ('altitude', 'circle_radius')] == ['1.10', '-1.0'],
      'gazebo.launch.py accepts aruco and hands altitude and ring radius to the mission (defaults as before)')

print('== the generated world ==')
world, drones, camera = read_world(args['world'])
names = [m.get('name') for m in world.findall('model')]
check(len(names) == len(set(names)) and sorted(drones) == [1, 2, 3, 4], 'world parses; four drones, no duplicate model names')
pads = [(round(d['pose'][0], 3), round(d['pose'][1], 3)) for _, d in sorted(drones.items())]
from drona_swarm.core import line_layout                  # noqa: E402
check(pads == [(round(p[0], 3), round(p[1], 3)) for p in line_layout(4, spacing_scale=float(mission['spacing_scale']))] and all(abs(d['pose'][5]) < 1e-9 for d in drones.values()),
      f'drones stand on the hardware pads, nose along +X: {pads}')
check(all(not any(v.startswith('plutox_id') for v in d['visuals']) and
          sum(v.startswith('aruco_plate') for v in d['visuals']) == 1 and sum(v.startswith('aruco_black') for v in d['visuals']) == 1 and
          3 <= len(d['boxes']) <= 18 and len(d['visuals']) - len(d['boxes']) >= 10 for d in drones.values()),
      f"each drone: colour disc replaced by a tag (white plate, black square, {min(len(d['boxes']) for d in drones.values()) - 2} to "
      f"{max(len(d['boxes']) for d in drones.values()) - 2} white boxes); body visuals kept")
black = [b for b in drones[1]['boxes'] if b[0].startswith('aruco_black')][0]
check(abs(black[2][0] - float(CONFIG['positioning']['marker_size_m'])) < 1e-9 and
      abs(black[1][2] + black[2][2] / 2 - wb.ARUCO_MARKER_HEIGHT) < 1e-9,
      f'the black square is the tag size and its top is marker_height_m ({wb.ARUCO_MARKER_HEIGHT*1000:.0f} mm)')
plate = [b for b in drones[1]['boxes'] if b[0].startswith('aruco_plate')][0]
size = float(CONFIG['positioning']['marker_size_m'])
check(abs(plate[2][0] - size * 1.4) < 1e-6 and abs(plate[1][2] + plate[2][2] / 2 - wb.ARUCO_PLATE_TOP) < 1e-9,
      f'white plate {plate[2][0]*1000:.0f} mm for a {size*1000:.0f} mm tag (20% border), top {wb.ARUCO_PLATE_TOP*1000:.0f} mm above the drone origin')
want_R = np.array(CONFIG['positioning']['camera_R'], float).reshape(3, 3)
lift = wb.ARUCO_MARKER_HEIGHT - float(CONFIG['positioning']['marker_height_m'])
want_T = np.array(CONFIG['positioning']['camera_T'], float) + [0, 0, lift]
check(camera is not None and np.allclose(camera['R'], want_R, atol=1e-6) and np.allclose(camera['T'], want_T),
      f"camera pose {' '.join(f'{v:.4g}' for v in camera['pose'])}: camera_R of hardware.yaml, camera_T raised by the "
      f"{lift*100:.0f} cm the model's tag sits higher than a real one")
check(camera['size'] == (1280, 720) and abs(camera['K'][0, 0] - CONFIG['positioning']['camera_matrix'][0]) < 1e-3 and
      camera['topic'] == wb.ARUCO_IMAGE_TOPIC and camera['info'] == wb.ARUCO_INFO_TOPIC and camera['rate'] == 30,
      f"camera 1280x720, {math.degrees(camera['hfov']):.1f} deg wide (focal {camera['K'][0, 0]:.0f} px, placeholder lens for the Lenovo FHD WC), 30 Hz")
check(world.find(".//sensor[@type='rgbd_camera']") is None and world.find("model[@name='perspective_camera_rig']") is not None,
      'the RGB-D camera is left out in this mode; the perspective camera stays')
check(np.allclose(adapter_params['camera_matrix'], camera['K'].reshape(-1)) and adapter_params['camera_R'] == list(want_R.reshape(-1)) and
      np.allclose(adapter_params['camera_T'], want_T) and
      abs(adapter_params['marker_height_m'] - (wb.ARUCO_MARKER_HEIGHT - launch_file.FLOOR_ALLOWANCE)) < 1e-12 and
      adapter_params['marker_size_m'] == size,
      'adapter intrinsics, pose and tag size agree with the world; tag height is set 2 cm short so the floor reads above zero')
UP = launch_file.FLOOR_ALLOWANCE
bridge = yaml.safe_load(Path(args['bridge_config']).read_text())
topics = [e['ros_topic_name'] for e in bridge]
check(wb.ARUCO_IMAGE_TOPIC in topics and wb.ARUCO_INFO_TOPIC in topics and '/clock' in topics and
      sum('/cmd_vel' in t for t in topics) == 4, 'bridge file carries the camera image and camera info next to the drone topics')
rng = np.random.default_rng(3)
worst = 0.0
for _ in range(200):
    q = rng.normal(size=4); q /= np.linalg.norm(q)
    w, x, y, z = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    link = rpy_matrix(*wb.camera_rpy_from_R(list(R.reshape(-1))))
    worst = max(worst, np.abs(np.column_stack((-link[:, 1], -link[:, 2], link[:, 0])) - R).max())
side = wb.camera_rpy_from_R([0., -1., 0., -1., 0., 0., 0., 0., -1.])
check(worst < 1e-9 and np.allclose(side, (0, math.pi / 2, 0)),
      'camera_R to Gazebo roll/pitch/yaw is exact for 200 random poses; the old RGB-D pose comes out as 0 1.5708 0')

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


def show(poses, frames=12, seed=0):
    for k in range(frames):
        frame = cv2.cvtColor(draw(camera, drones, poses, seed=seed + k), cv2.COLOR_GRAY2RGB)     # Gazebo sends rgb8
        msg = Image()
        msg.header.stamp = fakeros.TimeObj(nanoseconds=CTX.ns - 30_000_000).to_msg()
        msg.height, msg.width, msg.encoding, msg.step = frame.shape[0], frame.shape[1], 'rgb8', frame.shape[1] * 3
        msg.data = frame.tobytes()
        image_pub.publish(msg)
        CTX.run(1 / 30)
    return state_dict(out['state']), json.loads(out['yaw'].data), json.loads(out['status'].data)


def turn(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


ground = {n: d['pose'] for n, d in drones.items()}
states, yaws, status = show(ground)
worst = max(math.dist(states[f'd{n}']['p'], [ground[n][0], ground[n][1], ground[n][2] + UP]) for n in drones)
check(all(states[d]['valid'] for d in IDS) and worst < 0.02 and status['phase'] == 'TRACKING',
      f'on the pads: all four valid, each tag read as its own drone, within {worst*100:.1f} cm of where the model stands')
heights = [states[d]['p'][2] for d in IDS]
check(all(0.02 < h < 0.07 for h in heights),
      f'a drone on the floor reads {min(heights)*100:.1f} to {max(heights)*100:.1f} cm: above zero, as the mission needs')
check(max(abs(turn(yaws[d])) for d in IDS) < math.radians(3), 'heading read from the tag is the nose direction (0 deg) for every drone')
check(status['coverage']['ok'] and not status['coverage']['warnings'],
      f"coverage check passes for this camera and flight; tag {status['coverage']['levels'][0]['marker_px']:.0f} px wide on the pads")
radius, altitude = float(mission['circle_radius']), float(mission['altitude'])
ring = {n: [radius * math.cos(a), radius * math.sin(a), altitude + (0.25 if n % 2 else -0.1), 0, 0, yaw]
        for n, a, yaw in ((1, 0.3, 0.7), (2, 0.3 + math.pi / 2, -2.4), (3, 0.3 + math.pi, 1.9), (4, 0.3 - math.pi / 2, 3.0))}
CTX.params = {}
call = fakeros.call_service('/vision/reset_ids')
states, yaws, status = show(ring, frames=14, seed=50)
worst = max(math.dist(states[f'd{n}']['p'], [ring[n][0], ring[n][1], ring[n][2] + UP]) for n in drones)
worst_yaw = max(abs(turn(yaws[f'd{n}'] - ring[n][5])) for n in drones)
check(call.success and all(states[d]['valid'] for d in IDS) and worst < 0.03 and worst_yaw < math.radians(4),
      f'on the {radius:.2f} m ring at {altitude:.2f} m, turned to four headings: within {worst*100:.1f} cm and {math.degrees(worst_yaw):.1f} deg')
mirrored = cv2.flip(draw(camera, drones, ground), 1)
ids = pa.make_detector('DICT_4X4_50')(mirrored)[1]
check(ids is None or len(ids) < 4, 'a mirrored picture is not accepted as the same four tags (the tags are not symmetric)')

print('== other swarm sizes and settings ==')
six = wb.build_world(Path(SHARE) / 'worlds/indoor_rgbd_arena.sdf', 6, Path(tmp) / 'six.sdf', perspective=False,
                     aruco={'marker_size': 0.08, 'camera_xyz': [0, 0, 3.3], 'camera_R': list(want_R.reshape(-1)),
                            'width': 1280, 'height': 720, 'focal': 907.0, 'spacing_scale': 0.8, 'keep_rgbd': True})
world6, drones6, camera6 = read_world(six)
ids6 = [f'd{i}' for i in range(1, 7)]
engine = pa.ArucoLocalizer(ids6, list(range(6)), 0.08, marker_height=wb.ARUCO_MARKER_HEIGHT,
                           marker_yaw_offset=math.radians(90), image_gamma=2.2)
engine.set_intrinsics(camera6['K'], np.zeros(5), size=(1280, 720))
engine.set_extrinsics(camera6['R'], camera6['T'])
for k in range(8):
    engine.process(draw(camera6, drones6, seed=k), k / 30)
states6 = engine.states(7 / 30)
worst = max(math.dist(states6[f'd{n}']['p'], drones6[n]['pose'][:3]) for n in drones6)
check(sorted(drones6) == [1, 2, 3, 4, 5, 6] and all(s['valid'] for s in states6.values()) and worst < 0.06 and
      world6.find(".//sensor[@type='rgbd_camera']") is not None and
      all(not any('plutox_id' in v for v in d['visuals']) for d in drones6.values()),
      f'six drones under a 3.3 m camera: cloned drones get their own tags (ids 0 to 5), all located within {worst*100:.1f} cm; keep_rgbd keeps the RGB-D camera')
slow = launch_file.setup(dict(defaults, vision_mode='aruco', sim_speed='0.25', perspective_camera='false'))
slow_world = dict([a for a in slow if type(a).__name__ == 'IncludeLaunchDescription'][0].kwargs['launch_arguments'])['world']
factor = ET.parse(slow_world).getroot().find('world/physics/real_time_factor').text
check(float(factor) == 0.25 and 'x0.25' in slow_world and float(world.find('physics/real_time_factor').text) == 1.0 and
      ET.parse(slow_world).getroot().find("world/model[@name='perspective_camera_rig']") is None,
      'sim_speed:=0.25 writes a world that runs at a quarter of real time (for computers that render slowly); the default stays 1')
try:
    launch_file.setup(dict(defaults, vision_mode='aruco', sim_speed='3')); check(False, 'sim_speed 3 refused')
except RuntimeError as exc:
    check('sim_speed' in str(exc), 'a sim_speed above 1 is refused')
plain = wb.build_world(Path(SHARE) / 'worlds/indoor_rgbd_arena.sdf', 4, Path(tmp) / 'plain.sdf', perspective=True)
world_plain, drones_plain, camera_plain = read_world(plain)
check(camera_plain is None and all(any(v.startswith('plutox_id') for v in d['visuals']) and not d['boxes'] for d in drones_plain.values()) and
      [round(d['pose'][0], 2) for _, d in sorted(drones_plain.items())] == [-1.2, -0.4, 0.4, 1.2],
      'without aruco the builder output is as before: colour discs, original pads, no overhead webcam')
try:
    wb.build_world(Path(SHARE) / 'worlds/indoor_rgbd_arena.sdf', 4, Path(tmp) / 'bad.sdf',
                   aruco={'marker_size': 0.08, 'marker_ids': [0, 1, 1, 2], 'camera_xyz': [0, 0, 3], 'camera_R': list(want_R.reshape(-1)),
                          'width': 1280, 'height': 720, 'focal': 907.0})
    check(False, 'a repeated tag id is refused')
except ValueError:
    check(True, 'a repeated tag id is refused')
source = (Path(PKG) / 'drona_swarm/dashboard_server.py').read_text()
page = (Path(SHARE) / 'web/dashboard.html').read_text()
check("('truth', 'opencv') + MARKER_MODES" in source and "MARKER_MODES = ('aruco', 'whycon')" in source and 'value="aruco"' in page,
      'the dashboard offers the ArUco rehearsal in its localization list')

print(f"\n{'ALL SIMULATION ARUCO CHECKS PASSED' if not failed else str(failed) + ' SIMULATION ARUCO CHECK(S) FAILED'}")
sys.exit(1 if failed else 0)
