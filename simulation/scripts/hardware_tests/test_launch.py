"""hardware.launch.py + hardware.yaml checked against what each node really declares (test only)."""
import importlib.util, os, sys, tempfile, types
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fakeros
from fakeros import CTX, module
PKG, IFACES, CUSTOM, SHARE = sys.argv[1:5]
fakeros.load_interfaces('drona_interfaces', IFACES); fakeros.load_interfaces('custom_msgs', CUSTOM)
sys.path.insert(0, PKG)
fakeros.Logger.echo = False

class Record:
    def __init__(self, *args, **kwargs): self.args, self.kwargs = args, kwargs
class LaunchConfiguration:
    def __init__(self, name): self.name = name
    def perform(self, context): return context[self.name]
for name in ('LaunchDescription',): setattr(module('launch'), name, type(name, (Record,), {}))
for name in ('DeclareLaunchArgument', 'LogInfo', 'OpaqueFunction', 'SetEnvironmentVariable', 'EmitEvent', 'RegisterEventHandler'):
    setattr(module('launch.actions'), name, type(name, (Record,), {}))
module('launch.event_handlers').OnProcessExit = type('OnProcessExit', (Record,), {})
module('launch.events').Shutdown = type('Shutdown', (Record,), {})
module('launch.events').matches_action = lambda action: ('matches', action)
module('launch.events.process').ShutdownProcess = type('ShutdownProcess', (Record,), {})
module('launch.substitutions').LaunchConfiguration = LaunchConfiguration
module('launch_ros.actions').Node = type('Node', (Record,), {})
module('ament_index_python.packages').get_package_share_directory = lambda pkg: SHARE

failed = 0
def check(condition, text):
    global failed
    print(f"  {'PASS' if condition else 'FAIL'}  {text}"); failed += not condition

spec = importlib.util.spec_from_file_location('hardware_launch', Path(SHARE) / 'launch/hardware.launch.py')
launch_file = importlib.util.module_from_spec(spec); spec.loader.exec_module(launch_file)
description = launch_file.generate_launch_description()
context = {a.args[0]: a.kwargs['default_value'] for a in description.args[0] if type(a).__name__ == 'DeclareLaunchArgument'}
actions = launch_file.setup(context)
nodes = [a for a in actions if type(a).__name__ == 'Node']
env = [a for a in actions if type(a).__name__ == 'SetEnvironmentVariable']
by_exec = {}
for n in nodes: by_exec.setdefault(n.kwargs['executable'], []).append(n)
print('executables:', {k: len(v) for k, v in by_exec.items()})
check(env and env[0].args == ('DRONA_NUM_DRONES', '4') and actions.index(env[0]) == 0, 'DRONA_NUM_DRONES=4 is set before any node starts')
links = by_exec.get('pluto_link', [])
check(len(links) == 4 and [l.kwargs['namespace'] for l in links] == [f'drone_{i}' for i in range(1, 5)] and
      [l.kwargs['additional_env']['PLUTO_IP'] for l in links] == [f'192.168.4.{i}' for i in range(1, 5)] and
      all(l.kwargs['remappings'] == [('/drone_command', f'/drone_{i}/drone_command')] and l.kwargs['respawn'] for i, l in enumerate(links, 1)),
      'four plutonodes: own namespace, own IP, own command topic, respawn on')
check(all(len(by_exec.get(e, [])) == 1 for e in ('pluto_bridge', 'positioning_adapter', 'flight_logger', 'mission', 'controller',
                                                 'safety', 'collision_monitor', 'monitor', 'dashboard_server')),
      'bridge, adapter, logger, mission, controller, safety, collision monitor, monitor and dashboard each start once')
handlers = [a for a in actions if type(a).__name__ == 'RegisterEventHandler']
check(len(handlers) == 1 and handlers[0].args[0].kwargs['target_action'] is by_exec['pluto_bridge'][0] and
      any(type(a).__name__ == 'EmitEvent' for a in handlers[0].args[0].kwargs['on_exit']),
      'if pluto_bridge exits, the whole launch shuts down')
check('gazebo_command' not in by_exec and 'gazebo_truth' not in by_exec and 'truth_localization' not in by_exec,
      'no Gazebo node is started')
def params(executable):
    merged = {}
    for part in by_exec[executable][0].kwargs['parameters']: merged.update(part)
    return merged
check(all(params(e).get('use_sim_time') is False for e in by_exec if e != 'pluto_link' and e != 'static_transform_publisher'),
      'every node runs with use_sim_time False')

os.environ['DRONA_NUM_DRONES'] = '4'
from drona_swarm import pluto_bridge, positioning_adapter, flight_logger
from drona_swarm.mission import Mission
from drona_swarm.controller import Controller
from drona_swarm.safety import Safety
from drona_swarm.collision_monitor import CollisionMonitor
classes = {'pluto_bridge': (pluto_bridge.PlutoBridge, 'pluto_bridge'), 'positioning_adapter': (positioning_adapter.PositioningAdapter, 'positioning_adapter'),
           'flight_logger': (flight_logger.FlightLogger, 'flight_logger'), 'mission': (Mission, 'swarm_mission'),
           'controller': (Controller, 'swarm_controller'), 'safety': (Safety, 'swarm_safety'), 'collision_monitor': (CollisionMonitor, 'swarm_collision_monitor')}
with tempfile.TemporaryDirectory() as tmp:
    for executable, (cls, node_name) in classes.items():
        CTX.reset()
        given = {k: v for k, v in params(executable).items() if k != 'use_sim_time'}
        if executable == 'flight_logger': given['log_dir'] = tmp
        CTX.params = {node_name: given}
        try:
            node = cls()
            unknown = sorted(set(given) - set(node._params))
            check(node.get_name() == node_name and not unknown,
                  f'{executable}: starts with the launch parameters; all {len(given)} names are declared by the node' +
                  (f' (UNKNOWN: {unknown})' if unknown else ''))
            if executable == 'pluto_bridge':
                check(node.p['kv_xy'] == 2.0 and node.p['aux2'] == 1000 and len(node.config_yaw) == 4, 'bridge read its settings from hardware.yaml')
            if executable == 'mission':
                check(given['circle_radius'] == 0.58 and given['altitude'] == 0.75 and abs(node.radius_target - 0.58) < 1e-9
                      and given['spacing_scale'] == 0.9 and given['wave_period'] == 7.0,
                      'mission: ring radius 0.58 m, altitude 0.75 m, spacing 0.9, 7 s waves from hardware.yaml are accepted')
            if executable == 'positioning_adapter':
                check(node.engine.by_marker == {0: 'd1', 1: 'd2', 2: 'd3', 3: 'd4'} and node.engine.calibrated and
                      node.engine.intrinsics_size == (1280, 720) and node.engine.envelope == (1.14, 0.64) and
                      node.engine.coverage_policy == 'block' and abs(node.engine.marker_yaw_offset - 1.5708) < 1e-3,
                      'adapter: marker ids from the drone list, camera intrinsics and pose from the file, flight area from the file')
                check(node.p['capture_fourcc'] == 'MJPG' and node.p['capture_autofocus'] is False and node.p['capture_width'] == 1280 and
                      node.capture is None and 'Cannot open camera' in (node.engine.block_reason or ''),
                      'adapter: webcam capture settings read; with no camera in this sandbox it stays up and reports: ' + str(node.engine.block_reason)[:40])
            if hasattr(node, 'destroy_node'): node.destroy_node()
        except Exception as exc:
            check(False, f'{executable}: {type(exc).__name__}: {exc}')
source = (Path(PKG) / 'drona_swarm/dashboard_server.py').read_text()
check(all(f"'{k}'" in source for k in params('dashboard_server') if k != 'use_sim_time'), 'dashboard: every launch parameter name exists in dashboard_server.py')

print('values given at the arena')
arena = launch_file.setup(dict(context, ips='10.0.0.11, 10.0.0.12,10.0.0.13,10.0.0.14:9060', camera='/dev/video2', camera_height='2.95', altitude='0.70'))
arena_nodes = {}
for a in arena:
    if type(a).__name__ == 'Node': arena_nodes.setdefault(a.kwargs['executable'], []).append(a)
got = [(l.kwargs['additional_env']['PLUTO_IP'], l.kwargs['additional_env']['PLUTO_PORT']) for l in arena_nodes['pluto_link']]
check(got == [('10.0.0.11', '23'), ('10.0.0.12', '23'), ('10.0.0.13', '23'), ('10.0.0.14', '9060')],
      f'ips:= replaces the drone addresses, d1 first; an optional :port is taken: {got}')
arena_pos = {}
for part in arena_nodes['positioning_adapter'][0].kwargs['parameters']: arena_pos.update(part)
check(arena_pos['capture_source'] == '/dev/video2' and arena_pos['camera_T'] == [0.0, 0.0, 2.95],
      'camera:= and camera_height:= replace the camera device and the lens height')
arena_mission = {}
for part in arena_nodes['mission'][0].kwargs['parameters']: arena_mission.update(part)
check(arena_mission['altitude'] == 0.70 and abs(arena_pos['envelope_z_max'] - 1.05) < 1e-9,
      'altitude:= replaces the flight altitude and the height the coverage check uses (altitude + 0.35)')
from drona_swarm import positioning_adapter as pa_check
import numpy as np
report = pa_check.coverage_report(np.array(arena_pos['camera_matrix']).reshape(3, 3), np.zeros(5), np.array(arena_pos['camera_R']).reshape(3, 3),
                                  np.array(arena_pos['camera_T']), (1280, 720), arena_pos['marker_size_m'], arena_pos['marker_height_m'],
                                  (arena_pos['envelope_x'], arena_pos['envelope_y']), arena_pos['envelope_z_max'])
low = pa_check.coverage_report(np.array(arena_pos['camera_matrix']).reshape(3, 3), np.zeros(5), np.array(arena_pos['camera_R']).reshape(3, 3),
                               np.array(arena_pos['camera_T']), (1280, 720), arena_pos['marker_size_m'], arena_pos['marker_height_m'],
                               (arena_pos['envelope_x'], arena_pos['envelope_y']), 1.20)
check(report['ok'] and not low['ok'], 'a lens at 2.95 m: 0.85 m altitude does not fit, altitude 0.70 (lens height - 2.25) does')
summary = [a.args[0] if a.args else a.kwargs.get('msg') for a in arena if type(a).__name__ == 'LogInfo']
check(any('d4 10.0.0.14:9060 tag 3' in str(m) and '/dev/video2' in str(m) and '2.95 m' in str(m) and 'altitude 0.70' in str(m) for m in summary),
      'the launch log states which address and tag belong to which drone, the camera and its height')
for bad, why in ((dict(ips='10.0.0.1,10.0.0.2'), 'needs 4 addresses'), (dict(camera_height='0.4'), 'camera_height'), (dict(altitude='3'), 'altitude')):
    try:
        launch_file.setup(dict(context, **bad)); check(False, f'{bad} refused')
    except RuntimeError as exc:
        check(why in str(exc), f'{bad} is refused: {str(exc)[:70]}')

two = launch_file.setup(dict(context, count='2', ips='10.0.0.11,10.0.0.12'))
two_nodes = {}
for a in two:
    if type(a).__name__ == 'Node': two_nodes.setdefault(a.kwargs['executable'], []).append(a)
two_pos = {}
for part in two_nodes['positioning_adapter'][0].kwargs['parameters']: two_pos.update(part)
two_env = [a for a in two if type(a).__name__ == 'SetEnvironmentVariable']
check(len(two_nodes['pluto_link']) == 2 and two_pos['drone_marker_ids'] == [0, 1] and two_env[0].args == ('DRONA_NUM_DRONES', '2'),
      'count:=2 flies the first two drones of the file only: two links, tags 0 and 1, swarm size 2')
try:
    launch_file.setup(dict(context, count='1')); check(False, 'count 1 refused')
except RuntimeError as exc:
    check('count' in str(exc), 'count:=1 is refused (the swarm code needs at least two drones)')

print('rgbd_relay mode and dry run')
import yaml
cfg = yaml.safe_load((Path(SHARE) / 'config/hardware.yaml').read_text())
cfg['positioning']['mode'] = 'rgbd_relay'
with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
    yaml.safe_dump(cfg, f)
relay = launch_file.setup(dict(context, config=f.name, links='false'))
execs = [a.kwargs['executable'] for a in relay if type(a).__name__ == 'Node']
check(all(e in execs for e in ('static_transform_publisher', 'drone_detection_node', 'depth_localization_node', 'drone_tracking_node')) and
      'pluto_link' not in execs, 'rgbd_relay adds the existing colour-cap vision nodes and the camera transform; links:=false starts no plutonode')
print('whycon mode')
wcfg = yaml.safe_load((Path(SHARE) / 'config/hardware.yaml').read_text())
wcfg['positioning']['mode'] = 'whycon'
with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
    yaml.safe_dump(wcfg, f)
try:
    launch_file.setup(dict(context, config=f.name)); check(False, 'whycon with headings from vision refused')
except RuntimeError as exc:
    check('arm_yaw_source' in str(exc), 'whycon with bridge.arm_yaw_source: vision is refused (a ring has no heading)')
wcfg['bridge']['arm_yaw_source'] = 'config'
with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
    yaml.safe_dump(wcfg, f)
wy = launch_file.setup(dict(context, config=f.name))
wp = {}
for a in wy:
    if type(a).__name__ == 'Node' and a.kwargs.get('executable') == 'positioning_adapter':
        for part in a.kwargs['parameters']: wp.update(part)
CTX.params = {'positioning_adapter': {k: v for k, v in wp.items() if k != 'use_sim_time'}}
try:
    node = positioning_adapter.PositioningAdapter()
    pads = [tuple(round(v, 3) for v in p_) for p_ in node.engine.pads.values()]
    check(type(node.engine).__name__ == 'WhyconLocalizer' and wp['pad_spacing_scale'] == float(wcfg['mission'].get('spacing_scale', 1.0))
          and pads == [(-1.08, 0.0), (-0.36, 0.0), (0.36, 0.0), (1.08, 0.0)] and abs(node.engine.marker_size - wp['whycon_outer_m']) < 1e-12,
          f'positioning.mode whycon starts the WhyCon localizer; drones identified on the mission pads {pads}')
    node.destroy_node()
except Exception as exc:
    check(False, f'whycon adapter: {type(exc).__name__}: {exc}')
cfg['drones'][1]['ip'] = cfg['drones'][0]['ip']
with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
    yaml.safe_dump(cfg, f)
try:
    launch_file.setup(dict(context, config=f.name)); check(False, 'duplicate drone IPs are refused')
except RuntimeError as exc:
    check('own IP' in str(exc), 'duplicate drone IPs are refused with a clear message')
print('hybrid architecture (architecture:=hybrid)')
hy = launch_file.setup(dict(context, architecture='hybrid'))
hy_nodes = {}
for a in hy:
    if type(a).__name__ == 'Node': hy_nodes.setdefault(a.kwargs['executable'], []).append(a)
agents = hy_nodes.get('drone_agent', [])
def merged(node):
    out = {}
    for part in node.kwargs['parameters']: out.update(part)
    return out
check(len(agents) == 4 and [a.kwargs['name'] for a in agents] == [f'drone_agent_d{i}' for i in range(1, 5)] and
      [merged(a)['drone_id'] for a in agents] == ['d1', 'd2', 'd3', 'd4'] and all(merged(a)['backend'] == 'pluto' for a in agents),
      'one drone_agent per drone (d1..d4, Pluto backend)')
check(not any(e in hy_nodes for e in ('pluto_bridge', 'controller', 'safety')) and len(hy_nodes['pluto_link']) == 4 and
      all(len(hy_nodes.get(e, [])) == 1 for e in ('mission', 'positioning_adapter', 'collision_monitor', 'flight_logger', 'dashboard_server')),
      'no pluto_bridge, controller or safety; the four plutonodes, mission, camera, monitors and dashboard stay')
hm = merged(hy_nodes['mission'][0])
check(hm['architecture'] == 'hybrid' and hm['require_onboard_ready'] is False, 'mission runs as coordinator (readiness from the agents)')
hy_handlers = [a for a in hy if type(a).__name__ == 'RegisterEventHandler']
ok = len(hy_handlers) == 4
for i, h in enumerate(hy_handlers):
    exits = h.args[0].kwargs['on_exit']
    events = [e.kwargs['event'] for e in exits if type(e).__name__ == 'EmitEvent']
    ok = ok and h.args[0].kwargs['target_action'] is agents[i] and len(events) == 1 and \
        type(events[0]).__name__ == 'ShutdownProcess' and events[0].kwargs['process_matcher'] == ('matches', hy_nodes['pluto_link'][i])
check(ok, "if an agent exits, only ITS drone's plutonode is stopped (no whole-launch shutdown)")
a1 = merged(agents[0])
check(a1['min_separation'] == 0.50 and a1['prediction_separation'] == 0.56 and a1['on_peer_loss'] == 'land' and
      a1['kv_xy'] == 2.0 and a1['kp_xy'] == 1.2 and 'command_timeout' not in a1,
      'agents get the collision limits, the agent section, the bridge gains and the controller gains')
from drona_swarm.drone_agent import DroneAgent
CTX.reset()
given = {k: v for k, v in a1.items() if k != 'use_sim_time'}
CTX.params = {'drone_agent_d1': given}
try:
    node = DroneAgent('d1')
    unknown = sorted(set(given) - set(node._params))
    check(not unknown and node.p['on_peer_loss'] == 'land' and node.brain.p['peer_timeout'] == 0.5 and node.backend.p['kv_xy'] == 2.0,
          f'drone_agent starts with these parameters; all {len(given)} names are declared' + (f' (UNKNOWN: {unknown})' if unknown else ''))
    node.destroy_node()
except Exception as exc:
    check(False, f'drone_agent: {type(exc).__name__}: {exc}')
try:
    launch_file.setup(dict(context, architecture='mesh')); check(False, 'unknown architecture refused')
except RuntimeError as exc:
    check('architecture' in str(exc), 'architecture:=mesh is refused')
print(f"\n{'ALL LAUNCH CHECKS PASSED' if not failed else str(failed) + ' LAUNCH CHECK(S) FAILED'}")
sys.exit(1 if failed else 0)
