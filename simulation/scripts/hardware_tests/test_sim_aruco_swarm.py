"""ArUco localization of 2 to 10 simulated drones, checked without Gazebo (test only).

For every swarm size the launch in vision_mode:=aruco is built ( config/hardware.yaml for
4 drones, config/sim_swarm.yaml for every other count ), the generated world is read back and drawn by the renderer of test_sim_aruco.py,
and the frames go to the real positioning_adapter node. Checked per size:
  * DRONA_NUM_DRONES is set before positioning_adapter starts (it sizes core.IDS),
  * every drone carries its own tag id, and is read back as itself (no ID swaps),
  * the camera covers the flight area and the tags are large enough,
  * positions are right on the pads and along the real mission: line, line wave,
    line-to-ring transfer and the rotating ring with its vertical wave.
It does not check Gazebo's rendering, lighting or speed.

    python3 -I test_sim_aruco_swarm.py PKG IFACES CUSTOM [SHARE] [sizes...]
"""
import math
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent

if os.environ.get('DRONA_SWARM_CHILD') != '1':
    # One process per swarm size: core.IDS is fixed when drona_swarm.core is imported.
    args = sys.argv[1:]
    share = args[3] if len(args) > 3 and not args[3].isdigit() else args[0]
    # 4 drones fly the hardware rehearsal ( hardware.yaml ), checked by test_sim_aruco.py.
    sizes = [int(a) for a in args[3:] if a.isdigit()] or [2, 3, 5, 6, 7, 8, 9, 10]
    failed = []
    for n in sizes:
        env = dict(os.environ, DRONA_SWARM_CHILD='1', DRONA_NUM_DRONES=str(n))
        print(f'== {n} drones ==', flush=True)
        code = subprocess.call([sys.executable, '-I', __file__, args[0], args[1], args[2], share, str(n)], env=env)
        if code:
            failed.append(n)
    print('\nALL ARUCO SWARM-SIZE CHECKS PASSED (%s drones)' % ', '.join(map(str, sizes)) if not failed
          else f'\nARUCO SWARM-SIZE CHECKS FAILED for {failed} drones')
    sys.exit(1 if failed else 0)

# ---------------- one swarm size ----------------
PKG, IFACES, CUSTOM, SHARE, N = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4], int(sys.argv[5])
sys.argv = [sys.argv[0], PKG, IFACES, CUSTOM, SHARE]
# Reuse the stand-ins, the world reader and the renderer of test_sim_aruco.py without running its checks.
source = (HERE / 'test_sim_aruco.py').read_text()
prelude = source[:source.index("print('== the launch file in vision_mode:=aruco ==')")]
prelude = prelude.replace("os.environ['DRONA_NUM_DRONES'] = '4'", "")
namespace = {'__file__': str(HERE / 'test_sim_aruco.py'), '__name__': 'sim_aruco_helpers'}
exec(compile(prelude, 'test_sim_aruco.py', 'exec'), namespace)
g = namespace
check, load, read_world, draw = g['check'], g['load'], g['read_world'], g['draw']
fakeros, CTX, pa, wb, state_dict, IDS = g['fakeros'], g['CTX'], g['pa'], g['wb'], g['state_dict'], g['IDS']
Image, String, SwarmState, json, np, cv2, tempfile, yaml = (g['Image'], g['String'], g['SwarmState'], g['json'],
                                                            g['np'], g['cv2'], g['tempfile'], g['yaml'])
from drona_swarm import core                                           # noqa: E402

assert len(IDS) == N, f'core.IDS has {len(IDS)} drones, expected {N}'
assert N != 4, '4 drones use hardware.yaml: see test_sim_aruco.py'
CONFIG = yaml.safe_load((Path(SHARE) / 'config/sim_swarm.yaml').read_text())

tmp = tempfile.mkdtemp()
os.environ['ROS_HOME'] = tmp
launch_file = load(Path(SHARE) / 'launch/indoor_rgbd.launch.py', 'indoor_rgbd_launch')
description = launch_file.generate_launch_description()
defaults = {a.args[0]: a.kwargs['default_value'] for a in description.args[0] if type(a).__name__ == 'DeclareLaunchArgument'}
actions = launch_file.setup(dict(defaults, vision_mode='aruco', num_drones=str(N), perspective_camera='false'))
kinds = [type(a).__name__ for a in actions]
nodes = {a.kwargs['executable']: a for a in actions if type(a).__name__ == 'Node'}
env = [a for a in actions if kinds[actions.index(a)] == 'SetEnvironmentVariable']
adapter_node = nodes.get('positioning_adapter')
check(adapter_node is not None and env and
      env[0].args == ('DRONA_NUM_DRONES', str(N)) and actions.index(env[0]) < actions.index(adapter_node),
      f'ArUco launch: DRONA_NUM_DRONES={N} is set before positioning_adapter starts')
want_ids = [int(d['marker_id']) for d in CONFIG['drones']][:N]
params = adapter_node.kwargs['parameters'][0]
include = [a for a in actions if type(a).__name__ == 'IncludeLaunchDescription'][0]
args = dict(include.kwargs['launch_arguments'])
check(params['drone_marker_ids'] == want_ids and len(set(want_ids)) == N and float(args['circle_radius']) <= 0,
      f'one tag id per drone {want_ids}; the ring radius is the default for {N} drones')

world, drones, camera = read_world(args['world'])
import re as _re
import xml.etree.ElementTree as _ET
_models = _ET.parse(args['world']).getroot().find('world').findall('model')
floor_ids = {int(m_.group(1)) for m in _models if not m.get('name', '').startswith('drone_')
             for v in m.iter('visual') for m_ in [_re.match(r'aruco_(\d+)', v.get('name', ''))] if m_}
check(not floor_ids & set(want_ids), f'no drone tag id is also on the floor ( floor tags {sorted(floor_ids)} )')
check(sorted(drones) == list(range(1, N + 1)) and camera is not None and
      abs(camera['T'][2] - CONFIG['positioning']['camera_T'][2]) < 0.01,
      f'world: {N} tagged drones, simulated Lenovo FHD WC {camera["T"][2]:.2f} m up looking down')

# ---- the real adapter, fed with drawings of the world ----
CTX.reset()
CTX.params = {'positioning_adapter': {k: v for k, v in params.items() if k != 'use_sim_time'}}
node = pa.PositioningAdapter()
out = {}
rig = fakeros.Node('listener')
rig.create_subscription(SwarmState, '/swarm/estimated_state', lambda m: out.__setitem__('state', m), 10)
rig.create_subscription(String, '/vision/localization_status', lambda m: out.__setitem__('status', m), 10)
image_pub = rig.create_publisher(Image, wb.ARUCO_IMAGE_TOPIC, 10)
UP = launch_file.FLOOR_ALLOWANCE


def show(poses, frames=10, seed=0):
    for k in range(frames):
        frame = cv2.cvtColor(draw(camera, drones, poses, seed=seed + k, scale=3), cv2.COLOR_GRAY2RGB)
        msg = Image()
        msg.header.stamp = fakeros.TimeObj(nanoseconds=CTX.ns - 30_000_000).to_msg()
        msg.height, msg.width, msg.encoding, msg.step = frame.shape[0], frame.shape[1], 'rgb8', frame.shape[1] * 3
        msg.data = frame.tobytes()
        image_pub.publish(msg)
        CTX.run(1 / 30)
    return state_dict(out['state']), json.loads(out['status'].data)


def errors(states, poses):
    """Distance of every drone's estimate from the drone that carries its tag."""
    return {k: math.dist(states[f'd{k}']['p'], [poses[k][0], poses[k][1], poses[k][2] + UP]) for k in poses}


pads = {k: d['pose'] for k, d in drones.items()}
states, status = show(pads, frames=12)
err = errors(states, pads)
if os.environ.get('DEBUG'):
    for k in pads: print('   pad', k, [round(v,3) for v in pads[k][:3]], [round(v,3) for v in states[f'd{k}']['p']], states[f'd{k}']['valid'], round(err[k],3))
    print('   ', status.get('reason'), status['phase'])
px = status['coverage']['levels'][0]['marker_px']
check(all(states[d]['valid'] for d in IDS) and max(err.values()) < 0.02 and status['phase'] == 'TRACKING',
      f'on the pads: all {N} tracked, each tag read as its own drone, worst {max(err.values())*100:.1f} cm')
check(status['coverage']['ok'] and not status['coverage']['warnings'] and px >= 30,
      f'camera covers the +-1.26 m flight square up to 1.45 m; tags {px:.0f} px wide on the floor')

# Snapshots of the real mission (line wave, then circle) at the default settings.
initial = [tuple(pads[k][:3]) for k in range(1, N + 1)]
T = core.LINE_CIRCLE_TIMES
moments = {'line formed': T['takeoff'] + T['stabilize'] + T['line_formation'] + 0.5}
moments['line wave'] = moments['line formed'] + 10.0
moments['line to ring (highest stagger)'] = moments['line formed'] + 20.0 + T.get('to_circle', 8.0) / 2
total = core.line_circle_duration()
moments['ring wave'] = total - 25.0
moments['ring wave, later'] = total - 8.0
rng = np.random.default_rng(N)
for name, t in moments.items():
    positions, _, phase = core.line_circle_reference(t, initial, altitude=1.10, spacing_scale=1.0, wave_amplitude=0.10)
    poses = {k: [p[0], p[1], p[2], 0.0, 0.0, float(rng.uniform(-math.pi, math.pi)) if 'ring' in name else 0.0]
             for k, p in enumerate(positions, start=1)}
    fakeros.call_service('/vision/reset_ids')
    states, status = show(poses, frames=12, seed=100 + int(t))
    err = errors(states, poses)
    if os.environ.get('DEBUG') and max(err.values())>=0.03:
        for k in poses: print('   ', name, k, [round(v,3) for v in poses[k][:3]], [round(v,3) for v in states[f'd{k}']['p']], round(err[k],3))
    zs = [p[2] for p in positions]
    check(all(states[d]['valid'] for d in IDS) and max(err.values()) < 0.03,
          f'{name} ({phase}, z {min(zs):.2f}-{max(zs):.2f} m): all {N} tracked as themselves, worst {max(err.values())*100:.1f} cm')

sys.exit(1 if g['failed'] else 0)
