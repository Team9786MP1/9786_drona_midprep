"""Late data: strict on hardware, tolerant in simulation (test only).

The safety node latches a landing the moment the position data is late. That
is the hardware behaviour and must stay. The simulation launch widens the
limits (timing_tolerance) and lets the swarm hover for a moment (loss_grace),
because Gazebo's clock keeps running while a busy computer delivers late.
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fakeros                                            # noqa: E402
from fakeros import CTX                                   # noqa: E402

PKG, IFACES, CUSTOM = sys.argv[1], sys.argv[2], sys.argv[3]
SHARE = sys.argv[4] if len(sys.argv) > 4 else PKG
fakeros.load_interfaces('drona_interfaces', IFACES)
fakeros.load_interfaces('custom_msgs', CUSTOM)
sys.path.insert(0, PKG)
fakeros.Logger.echo = False
from drona_interfaces.msg import SwarmState, SwarmCommand, SwarmReference, SafetyStatus  # noqa: E402
from drona_swarm.core import IDS                          # noqa: E402
from drona_swarm.common import new_state, new_command, new_reference  # noqa: E402
from drona_swarm.safety import Safety                     # noqa: E402
from drona_swarm.controller import Controller             # noqa: E402

failed = 0


def check(condition, text):
    global failed
    print(f"  {'PASS' if condition else 'FAIL'}  {text}")
    failed += not condition


class Feeder(fakeros.Node):
    """Publishes a hovering swarm at 50 Hz. `delay` makes the position data that old; `on` stops it."""
    def __init__(self):
        super().__init__('feeder')
        self.on, self.delay, self.modes, self.commands = True, 0.0, [], []
        self.pos = [(-0.96 + 0.64*i, 0.0, 0.9) for i in range(len(IDS))]
        self.state_pub = self.create_publisher(SwarmState, '/swarm/estimated_state', 10)
        self.cmd_pub = self.create_publisher(SwarmCommand, '/swarm/control_request', 10)
        self.ref_pub = self.create_publisher(SwarmReference, '/swarm/reference', 10)
        self.create_subscription(SafetyStatus, '/swarm/safety_status', lambda m: self.modes.append((CTX.t, m.mode, m.reason)), 10)
        self.create_subscription(SwarmCommand, '/swarm/safe_command', lambda m: self.commands.append((CTX.t, m)), 10)
        self.create_timer(0.02, self.tick)

    def tick(self):
        if self.on:
            msg = new_state(self, {d: {'p': p, 'v': (0., 0., 0.)} for d, p in zip(IDS, self.pos)})
            ns = CTX.ns - int(self.delay * 1e9)
            msg.header.stamp.sec, msg.header.stamp.nanosec = ns // 1_000_000_000, ns % 1_000_000_000
            self.state_pub.publish(msg)
        self.cmd_pub.publish(new_command(self, {d: (0.05, 0., 0.) for d in IDS}))
        self.ref_pub.publish(new_reference(self, 'line', self.pos, [(0., 0., 0.)]*len(IDS)))


def rig(**safety_params):
    CTX.reset()
    CTX.params['swarm_safety'] = safety_params
    feeder, safety = Feeder(), Safety()
    CTX.run(1.0)
    return feeder, safety


def modes_since(feeder, t):
    return [m for when, m, _ in feeder.modes if when >= t]


def moving(feeder, t):
    return [any(abs(d.velocity.x) > 1e-9 for d in msg.drones) for when, msg in feeder.commands if when >= t]


print('== hardware settings (no grace, strict limits) ==')
f, s = rig()
check(s.loss_grace == 0.0 and abs(s.fresh - 0.25) < 1e-12 and f.modes[-1][1] == 'FLIGHT',
      'defaults: no grace, 0.25 s freshness limit, swarm in FLIGHT')
t = CTX.t; f.on = False; CTX.run(0.30)
check('TRACKING_LOSS_LAND' in modes_since(f, t) and 'HOLD' not in modes_since(f, t),
      'position data missing for 0.3 s: the landing is latched at once, exactly as before')
f.on = True; CTX.run(1.0)
check(f.modes[-1][1] == 'TRACKING_LOSS_LAND', 'and it stays latched when the data comes back')
f, s = rig()
t = CTX.t; f.delay = 0.30; CTX.run(0.2)
check('TRACKING_LOSS_LAND' in modes_since(f, t), 'position data 0.30 s old is refused (limit 0.25 s)')

print('== simulation settings (timing_tolerance 3, loss_grace 3 s) ==')
f, s = rig(timing_tolerance=3.0, loss_grace=3.0)
check(abs(s.fresh - 0.75) < 1e-12, 'freshness limit is 0.75 s')
t = CTX.t; f.delay = 0.50; CTX.run(1.0)
check(set(modes_since(f, t)) == {'FLIGHT'} and all(moving(f, t)), 'position data 0.5 s old: flight continues')
f.delay = 0.0; CTX.run(0.2)
t = CTX.t; f.on = False; CTX.run(3.5)          # last message ages past 0.75 s, then 2.75 s of hover
held = modes_since(f, t)
first_hold = next(when for when, m, _ in f.modes if when >= t and m == 'HOLD')
check('HOLD' in held and 'TRACKING_LOSS_LAND' not in held,
      'no camera data for 3.5 s (a rendering stall): the swarm hovers, nothing is latched')
check(not any(moving(f, first_hold + 0.021)), 'while hovering every drone is commanded zero velocity')
check('late' in f.modes[-1][2] and 'hovering' in f.modes[-1][2], f'the status says why: "{f.modes[-1][2]}"')
t = CTX.t; f.on = True; CTX.run(0.5)
check(f.modes[-1][1] == 'FLIGHT' and moving(f, t)[-1], 'the data comes back: flight resumes by itself')
t = CTX.t; f.on = False; CTX.run(4.5)
check(f.modes[-1][1] == 'TRACKING_LOSS_LAND', 'no data for 4.5 s (longer than the grace): the landing is latched, as it must be')
check('d1' in f.modes[-1][2] and 'without a valid camera position' in f.modes[-1][2],
      f'the landing reason names the drones: "{f.modes[-1][2][:90]}"')
f.on = True; CTX.run(1.0)
check(f.modes[-1][1] == 'TRACKING_LOSS_LAND', 'and it stays latched')

print('== guards ==')
for name, params in (('timing_tolerance 0.5', {'timing_tolerance': 0.5}), ('timing_tolerance 9', {'timing_tolerance': 9.0}),
                     ('loss_grace 10 s', {'loss_grace': 10.0}), ('negative loss_grace', {'loss_grace': -1.0})):
    CTX.reset(); CTX.params['swarm_safety'] = params
    try:
        Safety(); check(False, f'{name} refused')
    except ValueError:
        check(True, f'{name} is refused')
CTX.reset(); c = Controller()
check(abs(c.fresh - 0.25) < 1e-12, 'controller keeps its 0.25 s limit unless told otherwise')

print('== launch files ==')
text = (Path(SHARE) / 'launch/gazebo.launch.py').read_text()
hardware = (Path(SHARE) / 'launch/hardware.launch.py').read_text()
for node in ('gazebo_truth', 'gazebo_command', 'truth_localization', 'mission', 'controller', 'safety'):
    start = text.index(f"executable='{node}'"); block = text[start:text.index("output='screen'", start)]
    check('tolerance' in block, f'simulation launch gives the tolerance to {node}')
check("'timing_tolerance',default_value='3.0'" in text and "'loss_grace',default_value='3.0'" in text and
      "'loss_grace':f('loss_grace')" in text,
      'simulation defaults: tolerance 3.0, grace 3.0 s, also given to the hybrid drone agents')
indoor = (Path(SHARE) / 'launch/indoor_rgbd.launch.py').read_text()
check("'loss_grace': '3.0'" in indoor, 'indoor_rgbd.launch.py (and so the dashboard launch) uses the 3 s grace')

print('== hybrid drone agent: own position late ==')
from drona_swarm import hybrid_core as hc
check(hc.AGENT_DEFAULTS['loss_grace'] == 0.0, 'agent default grace 0 (hardware lands at once)')
for grace, gap, want in ((0.0, 0.3, 'EMERGENCY'), (3.0, 2.0, 'HOLD'), (3.0, 3.2, 'EMERGENCY')):
    b = hc.AgentBrain('d1', ['d1', 'd2'], {'loss_grace': grace})
    b.state, b.active, b.takeoff_at = hc.AIR, {'command': 'FLY', 'plan_id': 1, 'start_time': 0.0, 'kind': 'line'}, 0.0
    b.coordinator_fresh = lambda t: True
    b.peers.fresh = lambda d, t: True
    b.peers.get = lambda d: {'mode': 'FLYING', 'reason': '', 'intent': 'NONE', 'plan_id': 1, 'position': (0.8, 0, 1), 'velocity': (0, 0, 0), 'position_valid': True}
    backend = {'ready': True, 'problem': '', 'landed': False}
    lost = {'p': (0., 0., 1.), 'v': (0., 0., 0.), 'valid': False, 'age': None}
    out = None
    for k in range(int(gap / 0.02) + 1):
        out = b.step(10.0 + k * 0.02, 0.02, lost, backend)
    mode = 'EMERGENCY' if b.state == hc.EMERGENCY else 'HOLD' if out['action'] == hc.A_HOLD else out['action']
    check(mode == want and (mode != 'HOLD' or out['velocity'] == (0., 0., 0.)),
          f'loss_grace {grace:.0f} s, own position missing {gap:.1f} s: {mode} ({b.reason[:70]})')
check('timing_tolerance' not in hardware and 'loss_grace' not in hardware,
      'hardware.launch.py sets neither: the real swarm keeps the strict limits')

print()
print('ALL TIMING CHECKS PASSED' if not failed else f'{failed} TIMING CHECK(S) FAILED')
sys.exit(1 if failed else 0)
