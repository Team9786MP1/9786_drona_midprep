"""Dashboard localization-error columns, both architectures, offline (test only).

    python3 -I test_dashboard_loc.py <drona_swarm pkg> <drona_interfaces> <custom_msgs>

Feeds the real dashboard node ground truth, a camera estimate with a known
error, the mission reference (central) or the agents' own targets
(/swarm/peer_state, hybrid), and checks what its snapshot reports: the
localization error, the target and its source, the architecture, and that
stale camera or truth data is not counted.
"""
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import closed_loop as cl                                   # noqa: E402  (loads the interfaces)
from closed_loop import check                              # noqa: E402
import fakeros                                             # noqa: E402

# Extra stand-ins the dashboard imports (it is not used by the flight tests).
class _Group: pass
fakeros.module('rclpy.callback_groups').ReentrantCallbackGroup = _Group
fakeros.module('rclpy.executors').MultiThreadedExecutor = object
for _n in ('Parameter', 'ParameterType', 'ParameterValue'):
    setattr(fakeros.module('rcl_interfaces.msg'), _n, type(_n, (), {}))
fakeros.module('rcl_interfaces.srv').SetParameters = type('SetParameters', (), {})
fakeros.Node.get_topic_names_and_types = lambda self: []
import drona_swarm.dashboard_server as ds                  # noqa: E402
from drona_interfaces.msg import PeerState, SwarmState, SwarmReference   # noqa: E402
from drona_interfaces.msg import DroneReference, DroneState   # noqa: E402

IDS = ['d1', 'd2', 'd3', 'd4']
TRUTH = {'d1': (-0.9, 0.0, 0.9), 'd2': (-0.3, 0.0, 0.9), 'd3': (0.3, 0.0, 0.9), 'd4': (0.9, 0.0, 0.9)}
CAM_ERR = (0.012, -0.005, 0.021)                 # known camera error: 1.30 cm horizontal, 2.1 cm height
REF_OFFSET = (0.04, 0.03, -0.02)                 # target 5 cm horizontally away from the drone
AGENT_OFFSET = (-0.06, 0.08, 0.0)                # agents' own target: 10 cm away

clock = [1000.0]
ds.time.monotonic = lambda: clock[0]


from geometry_msgs.msg import Point                        # noqa: E402
from nav_msgs.msg import Odometry                          # noqa: E402


def P(x, y, z):
    return Point(x=float(x), y=float(y), z=float(z))


def Odom(p):
    m = Odometry()
    m.pose.pose.position = P(*p)
    m.pose.pose.orientation.w = 1.0
    return m


def estimate():
    m = SwarmState()
    m.drones = []
    for d in IDS:
        s = DroneState(drone_id=d)
        s.position = P(*(TRUTH[d][k] + CAM_ERR[k] for k in range(3)))
        s.valid, s.confidence = True, 0.9
        m.drones.append(s)
    return m


def reference():
    m = SwarmReference()
    m.drones = []
    for d in IDS:
        r = DroneReference(drone_id=d)
        r.position = P(*(TRUTH[d][k] + REF_OFFSET[k] for k in range(3)))
        m.drones.append(r)
    return m


def peer(d, mode='FLYING', plan_id=3):
    m = PeerState()
    m.drone_id, m.mode, m.intent, m.reason, m.phase = d, mode, 'NONE', '', 'circle_wave'
    m.plan_id, m.plan_clock, m.lag, m.armed, m.position_valid = plan_id, 12.0, 0.0, True, True
    m.target = P(*(TRUTH[d][k] + AGENT_OFFSET[k] for k in range(3)))
    return m


def feed(node, arch):
    for i, d in enumerate(IDS, start=1):
        node.on_odom(d, Odom(TRUTH[d]))
    node.on_estimate(estimate())
    node.on_reference(reference())
    if arch == 'hybrid':
        for d in IDS:
            node.on_peer(peer(d))


def by_id(snap):
    return {d['id']: d for d in snap['drones']}


node = ds.DashboardNode()
want_xy, want_3d = math.hypot(CAM_ERR[0], CAM_ERR[1]), math.dist((0, 0, 0), CAM_ERR)

print('\n== central ==')
feed(node, 'central')
snap = node.snapshot(); d = by_id(snap)
check(snap['architecture'] == 'central', 'no drone agents heard -> central')
check(all(abs(d[i]['estimate_error_m'] - want_3d) < 1e-9 for i in IDS),
      f'localization error = |camera - truth| = {100 * want_3d:.2f} cm for every drone')
check(all(d[i]['target_source'] == 'mission' and
          math.dist(d[i]['target'], [TRUTH[i][k] + REF_OFFSET[k] for k in range(3)]) < 1e-9 for i in IDS),
      'target = mission /swarm/reference')

print('\n== hybrid ==')
node = ds.DashboardNode()
feed(node, 'hybrid')
snap = node.snapshot(); d = by_id(snap)
check(snap['architecture'] == 'hybrid', 'drone agents heard -> hybrid')
check(all(abs(d[i]['estimate_error_m'] - want_3d) < 1e-9 for i in IDS),
      'localization error is computed the same way (same /swarm/estimated_state)')
check(all(d[i]['target_source'] == 'agent' and
          math.dist(d[i]['target'], [TRUTH[i][k] + AGENT_OFFSET[k] for k in range(3)]) < 1e-9 for i in IDS),
      "target = each agent's own target from /swarm/peer_state")
node.on_peer(peer('d2', mode='READY', plan_id=0))
check(by_id(node.snapshot())['d2']['target_source'] == 'mission',
      'an agent without a plan falls back to the mission reference')

print('\n== stale data ==')
clock[0] += 0.6                                   # camera 0.6 s old; truth still fresh enough
for i, dd in enumerate(IDS, start=1):
    node.on_odom(dd, Odom(TRUTH[dd]))
d = by_id(node.snapshot())
check(all(d[i]['estimate'] is None and d[i]['estimate_error_m'] is None for i in IDS),
      'camera estimate older than 0.5 s is not reported or counted')
node.on_estimate(estimate())
clock[0] += 1.2                                   # truth now 1.2 s old
node.on_estimate(estimate())
d = by_id(node.snapshot())
check(all(d[i]['estimate_error_m'] is None for i in IDS), 'no error against ground truth older than 1 s')

print('\n== export columns (dashboard.html) ==')
html = (Path(cl.PKG) / 'web/dashboard.html').read_text()
cols = ['est_x', 'est_y', 'est_z', 'est_valid', 'est_conf', 'loc_err_xy', 'loc_err_z', 'loc_err_3d',
        'tgt_x', 'tgt_y', 'tgt_z', 'track_err_xy', 'track_err_z', 'tgt_src']
check(all(f"'{c}'" in html for c in cols) and "'architecture'" in html and "'phase'" in html,
      'Export CSV has the camera, error, target, phase and architecture columns')
print(f'\nALL CHECKS PASSED' if check.failed == 0 else f'\n{check.failed} CHECK(S) FAILED')
sys.exit(1 if check.failed else 0)
