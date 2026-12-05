"""Hybrid architecture: drone agents + coordinator, offline (test only).

    python3 -I test_hybrid.py <drona_swarm pkg> <drona_interfaces> <custom_msgs> [-v]

Part A  hybrid_core on its own (plan reference, agreement, separation, clock).
Part B  four agents with the Pluto backend against the simulated Pluto of
        closed_loop.py (same plant, camera and tracking filter), coordinator =
        the real mission node. Faults: coordinator stops, an agent stops, a
        drone's telemetry freezes, the camera is lost, a lossy peer network, a
        drone that cannot keep up (shared plan clock).
Part C  four agents with the Gazebo backend through the real gazebo_command
        (input_mode agents) and a kinematic stand-in for Gazebo.
"""
import math
import random
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import closed_loop as cl                                   # noqa: E402  (loads the interfaces)
from closed_loop import CTX, call_service, check, rms, SCALE, IDS  # noqa: E402
import fakeros                                             # noqa: E402
from drona_swarm import hybrid_core as hc                  # noqa: E402
from drona_swarm import core                               # noqa: E402
from drona_swarm.drone_agent import DroneAgent             # noqa: E402
from drona_swarm.mission import Mission                    # noqa: E402
from drona_swarm.collision_monitor import CollisionMonitor  # noqa: E402
from drona_swarm.flight_logger import FlightLogger         # noqa: E402
from drona_swarm.gazebo_command import GazeboCommand       # noqa: E402
from drona_swarm.common import new_state                   # noqa: E402
from drona_interfaces.msg import PeerState, SwarmState     # noqa: E402
from geometry_msgs.msg import Twist                        # noqa: E402
from std_msgs.msg import Bool                              # noqa: E402
from sensor_msgs.msg import Imu, FluidPressure             # noqa: E402

CIRCLE_AT = 6 + 3 + 6 + 20 + 8          # s after start: line_circle_wave reaches circle_wave


# ==========================================================================
# Part A: hybrid_core
# ==========================================================================
def part_a():
    print('\n== A. hybrid_core ==')
    pads = [(SCALE * (-1.2 + 2.4 * i / (len(IDS) - 1)), 0.0, 0.023) for i in range(len(IDS))]
    plan = {'plan_id': 7, 'command': 'FLY', 'kind': 'line_circle_wave', 'start_time': 100.0, 'altitude': 1.1,
            'spacing_scale': SCALE, 'radius': core.default_ring_radius(len(IDS), SCALE), 'wave_amplitude': 0.1,
            'wave_period': 10.0, 'line_wave_sec': 20.0, 'drone_ids': list(IDS),
            'start_positions': pads, 'start_velocities': [(0., 0., 0.)] * len(IDS)}
    worst = 0.0
    for k in range(0, 900):
        t = 100.0 + 0.1 * k
        a = hc.plan_reference(plan, t)
        b = core.line_circle_reference(t - 100.0, pads, altitude=1.1, spacing_scale=SCALE, radius=plan['radius'],
                                       wave_amplitude=0.1, wave_period=10.0, line_wave_sec=20.0)
        worst = max(worst, max(math.dist(p, q) for p, q in zip(a[0], b[0])))
        assert a[2] == b[2]
    check(worst < 1e-12, f'an agent computes exactly the mission reference from the plan ({worst:.1e} m)')
    check(hc.check_plan(plan, IDS) == '' and hc.check_plan(dict(plan, drone_ids=['d1']), IDS) != '' and
          hc.check_plan(dict(plan, altitude=float('nan')), IDS) != '', 'plans for another swarm or with NaN are rejected')
    check(hc.strictest('NONE', 'HOLD') == 'HOLD' and hc.strictest('HOLD', 'LAND', 'NONE') == 'LAND' and
          hc.strictest() == 'NONE', 'agreement rule: LAND > HOLD > NONE')
    p = hc.AGENT_DEFAULTS
    check(hc.clock_rate(0.05, p) == 1.0 and abs(hc.clock_rate(0.20, p) - 0.75) < 1e-9 and hc.clock_rate(1.0, p) == 0.5,
          'plan clock: full speed up to 10 cm lag, half speed from 30 cm')
    kw = dict(min_separation=0.5, prediction_separation=0.56, prediction_sec=0.65, recovery_speed=0.22,
              column_margin=0.3, repulsion_gain=0.05, repulsion_range=0.55)
    peer = {'id': 'd2', 'p': (0.7, 0., 1.), 'v': (0., 0., 0.), 'column': False}
    v, d, who = hc.separation_velocity((0., 0., 1.), (0.4, 0., 0.), [peer], **kw)
    check(abs(v[0] - 0.2) < 1e-9 and who == 'd2', f'half the closing speed towards a peer predicted inside 0.56 m is removed (reciprocal) ({v[0]:.3f} m/s)')
    v, _, _ = hc.separation_velocity((0., 0., 1.), (-0.3, 0.2, 0.), [peer], **kw)
    check(abs(v[0] + 0.3) < 1e-9 and abs(v[1] - 0.2) < 1e-9, 'moving away or sideways is left alone')
    v, _, _ = hc.separation_velocity((0., 0., 1.), (0., 0., 0.), [dict(peer, p=(0.4, 0., 1.))], **kw)
    check(v[0] < -0.2, f'too close: pushed away ({v[0]:.2f} m/s)')
    column = {'id': 'd2', 'p': (0.3, 0., 1.2), 'v': (0., 0., 0.), 'column': True}
    v, _, _ = hc.separation_velocity((0., 0., 0.5), (0., 0., 0.), [column], **kw)
    check(v[0] < -0.2 and v[2] == 0.0, 'a lost drone above is a column: pushed sideways, not down')
    v, _, _ = hc.separation_velocity((0., 0., 2.5), (0., 0., 0.), [column], **kw)
    check(v == (0., 0., 0.), 'well above a lost drone nothing happens')
    check(hc.repulsion(0.6, 0.05, 0.55) == 0.0 and hc.repulsion(0.3, 0.05, 0.55) > hc.repulsion(0.5, 0.05, 0.55) > 0,
          'paper repulsion term: zero beyond 0.55 m, growing as drones close in')
    try:
        hc.AgentBrain('d1', IDS, {'on_peer_loss': 'panic'})
        bad = False
    except ValueError:
        bad = True
    check(bad, 'an unknown policy is refused at start-up')


# ==========================================================================
# Part B: Pluto backend against the simulated Pluto
# ==========================================================================
class HybridRig(cl.Rig):
    """closed_loop.Rig plus: telemetry only to agents that exist, the firmware's
    signal-loss landing for a drone whose agent stopped, tracking error measured
    against each agent's OWN target, and an optional lossy peer network."""

    def __init__(self, agents, **kw):
        self.agents = agents
        super().__init__(**kw)
        self.silent = {}                     # drone -> time its agent stopped
        self.queue = []                      # delayed peer messages
        self.loss, self.delay = 0.0, 0.0
        self.rng = random.Random(3)
        self.create_timer(0.001, self.deliver)
        self.plan_clocks = []                # (t, spread of agent plan clocks, rates)

    def send_telemetry(self):
        for d, plant in self.plants.items():
            entry = CTX.services.get(f'/drone_{plant.index}/pluto_service')
            if entry:
                entry[1](plant.telemetry(), entry[0].Response())

    def physics(self):
        for d, at in self.silent.items():
            plant = self.plants[d]
            if CTX.t - at > 1.0 and plant.armed and not plant.landing:
                plant.landing = True                 # MagisV2 signal-loss LAND
                plant.events.append((CTX.t, 'SIGNAL_LOSS_LAND'))
        super().physics()

    def record(self):
        super().record()
        live = [a for d, a in self.agents.items() if d not in self.silent and a.last_out]
        if live and all(a.last_out['mode'] == 'FLYING' for a in live):
            clocks = [a.brain.clock for a in live]
            self.plan_clocks.append((CTX.t, max(clocks) - min(clocks), min(a.brain.rate for a in live)))
        for d, agent in self.agents.items():
            out = agent.last_out
            plant = self.plants[d]
            if out and plant.armed and out['mode'] == 'FLYING' and out['phase'] in hc.FORMATION_PHASES:
                e = [plant.p[k] - out['target'][k] for k in range(3)]
                self.history['error'].setdefault('own_' + out['phase'], []).append((math.hypot(e[0], e[1]), abs(e[2])))

    def lossy(self, agent):
        original = agent.peer_pub.publish

        def publish(msg):
            if self.rng.random() < self.loss:
                return
            self.queue.append((CTX.t + self.rng.uniform(0.0, self.delay), msg, original))
        agent.peer_pub.publish = publish

    def deliver(self):
        due = [item for item in self.queue if item[0] <= CTX.t]
        self.queue = [item for item in self.queue if item[0] > CTX.t]
        for _, msg, send in due:
            send(msg)


def build(tmp, agent_params=None, mission_params=None, **rig_args):
    CTX.reset()
    CTX.params = {'swarm_mission': dict({'architecture': 'hybrid', 'require_onboard_ready': False,
                                         'initial_mission': 'line', 'spacing_scale': SCALE}, **(mission_params or {})),
                  'flight_logger': {'log_dir': str(tmp), 'source': 'hardware', 'rate_hz': 20}}
    for d in IDS:
        CTX.params[f'drone_agent_{d}'] = dict({'backend': 'pluto'}, **(agent_params or {}))
    agents = {d: DroneAgent(d) for d in IDS}
    rig = HybridRig(agents, **rig_args)
    nodes = {'agents': agents, 'rig': rig, 'mission': Mission(), 'collision': CollisionMonitor(),
             'logger': FlightLogger()}
    return nodes


def start(nodes):
    CTX.run(3.0)
    for _ in range(40):
        answer = call_service('/mission/select_line_circle_wave')
        if answer.success:
            return answer
        CTX.run(0.1)
    return answer


def modes(nodes):
    return {d: (a.last_out or {}).get('mode') for d, a in nodes['agents'].items()}


def events(rig, name):
    return {d: [t for t, e in p.events if e == name] for d, p in rig.plants.items()}


def all_down(rig):
    return (all(not p.armed and p.p[2] <= p.floor + 1e-6 for p in rig.plants.values()) and
            not any(e == 'DISARM_IN_AIR' for p in rig.plants.values() for _, e in p.events))


def kill_agent(nodes, d):
    nodes['rig'].silent[d] = CTX.t
    nodes['agents'][d].destroy_node()


def scenario_nominal(tmp):
    print('\n== B1. hybrid: line wave, circle wave, LAND plan, second take-off ==')
    nodes = build(tmp)
    rig, agents = nodes['rig'], nodes['agents']
    CTX.run(3.0)
    check(set(modes(nodes).values()) == {'READY'}, f'every agent READY on the pads ({modes(nodes)})')
    links = [(a.id, d, h) for a in agents.values() for d, h in a.heard().items()]
    check(len(links) == len(IDS) * (len(IDS) - 1) and all(h['fresh'] and h['age_ms'] <= 80 and h['messages'] >= 60
                                                           for _, _, h in links),
          f'every agent hears every other agent: {len(links)} links, newest message at most '
          f'{max(h["age_ms"] for _, _, h in links)} ms old, at least {min(h["messages"] for _, _, h in links)} messages each in 3 s')
    from drona_swarm.peer_links import render
    table = render({a.id: {'drone': a.id, 'heard': a.heard(), 'mode': a.last_out['mode'], 'intent': a.last_out['intent'],
                           'plan_clock': a.last_out['plan_clock'], 'coordinator': 'ok', 'lost_peers': {}}
                    for a in agents.values()}, {})
    check(table.count('ms') >= len(links) and 'LOST' not in table and '--' not in table.split('messages per second')[0],
          'peer_links table: a time on every link')
    if '-v' in sys.argv:
        print(table)
    check(all(p.msg.rc_aux4 == 1200 and p.msg.command_type == 0 for p in rig.plants.values()),
          'drones are held disarmed before a plan arrives')
    answer = call_service('/mission/select_line_circle_wave')
    check(answer.success, f'coordinator sends the FLY plan: {answer.message}')
    CTX.run(75.0)
    check(set(modes(nodes).values()) == {'FLYING'} and all(not a.brain.events or 'EMERGENCY' not in a.brain.events[-1][1]
                                                           for a in agents.values()), f'all agents flying, no emergency ({modes(nodes)})')
    check(all(len(events(rig, 'TAKEOFF')[d]) == 1 for d in IDS), 'each drone got exactly one take-off command')
    takeoffs = [events(rig, 'TAKEOFF')[d][0] for d in IDS]
    check(max(takeoffs) - min(takeoffs) < 0.05, f'take-off commands within {1000*(max(takeoffs)-min(takeoffs)):.0f} ms of each other')
    check('circle_wave' in rig.history['phases'], f"coordinator shows circle_wave (phases {rig.history['phases']})")
    wave = rig.history['error'].get('own_circle_wave', [])
    line = rig.history['error'].get('own_line_wave', [])
    check(wave and rms([r[0] for r in wave]) < 0.10, f'circle wave horizontal RMS error {rms([r[0] for r in wave])*100:.1f} cm (< 10)')
    check(wave and rms([r[1] for r in wave]) < 0.08, f'circle wave vertical RMS error {rms([r[1] for r in wave])*100:.1f} cm (< 8)')
    check(line and rms([r[0] for r in line]) < 0.10, f'line wave horizontal RMS error {rms([r[0] for r in line])*100:.1f} cm (< 10)')
    spread = max(s for _, s, _ in rig.plan_clocks)
    check(spread < 0.02, f'agents agree on the plan clock within {spread*1000:.1f} ms')
    check(rig.history['min_sep'] > 0.50, f"true separation stayed above 0.50 m ({rig.history['min_sep']:.2f})")
    answer = call_service('/mission/land')
    check(answer.success, f'LAND plan accepted: {answer.message}')
    CTX.run(16.0)
    check(all_down(rig), 'all drones landed and disarmed, none disarmed in the air')
    check(set(modes(nodes).values()) == {'READY'}, f'agents back to READY after the landing ({modes(nodes)})')
    for _ in range(40):          # from where they landed: the circle mission, as in closed_loop.py
        answer = call_service('/mission/select_circle', data=True)
        if answer.success:
            break
        if 'separation' in answer.message:
            # Where the drones landed depends on the ring's speed; when the straight
            # move to the ring would bring two too close, the preflight refuses it
            # (correctly) and the line-then-ring mission is flown instead.
            answer = call_service('/mission/select_line_circle_wave')
            if answer.success:
                break
        CTX.run(0.1)
    CTX.run(10.0)
    if answer.success:
        check(all(p.armed and p.p[2] > 0.8 for p in rig.plants.values()), f'second plan takes off again ({answer.message})')
    else:
        # Where the drones come down depends on the ring speed. From some landing
        # spots every way to the formation passes two drones too close: the
        # preflight refuses, and nothing arms. Move the drones and start again.
        check(('separation' in answer.message or 'within' in answer.message) and
              not any(p.armed for p in rig.plants.values()),
              f'second plan from the landing spots refused by the preflight, nothing armed ({answer.message})')
    nodes['logger'].destroy_node()
    return rig


def fly_to_circle(nodes, extra=12.0):
    answer = start(nodes)
    CTX.run(CIRCLE_AT + extra)
    rig = nodes['rig']
    ok = answer.success and all(p.armed and p.p[2] > 0.5 for p in rig.plants.values())
    check(ok, f"flying the circle wave before the fault ({modes(nodes)})")
    return ok


def scenario_coordinator(tmp):
    print('\n== B2. coordinator (mission node) stops during the circle wave ==')
    nodes = build(tmp)
    rig, agents = nodes['rig'], nodes['agents']
    if not fly_to_circle(nodes):
        return
    t0 = CTX.t
    nodes['mission'].destroy_node()
    rig.history['error'] = {}
    CTX.run(12.0)
    check(set(modes(nodes).values()) == {'FLYING'} and not any(events(rig, 'LAND').values()),
          f'12 s later the agents still fly the plan on their own ({modes(nodes)})')
    wave = rig.history['error'].get('own_circle_wave', [])
    check(wave and rms([r[0] for r in wave]) < 0.10, f'circle wave without coordinator: RMS {rms([r[0] for r in wave])*100:.1f} cm')
    CTX.run(6.0)
    land = [t - t0 for d in IDS for t in events(rig, 'LAND')[d]]
    check(len(land) == len(IDS) and max(land) - min(land) < 0.3,
          f'after the 15 s grace all four land together ({min(land, default=0):.1f}-{max(land, default=0):.1f} s after the stop)')
    CTX.run(12.0)
    check(all_down(rig), 'all landed and disarmed, none disarmed in the air')
    check(rig.history['min_sep'] > 0.45, f"separation never under {rig.history['min_sep']:.2f} m")
    nodes['logger'].destroy_node()


def scenario_agent_stops(tmp, policy):
    print(f'\n== B3. agent d2 stops during the circle wave (on_peer_loss: {policy}) ==')
    nodes = build(tmp, agent_params={'on_peer_loss': policy})
    rig, agents = nodes['rig'], nodes['agents']
    if not fly_to_circle(nodes):
        return
    t0 = CTX.t
    kill_agent(nodes, 'd2')
    CTX.run(2.0)
    others = [d for d in IDS if d != 'd2']
    lost_at = [t - t0 for d in others for t, e in agents[d].brain.events if e.startswith('peer d2 lost') and t >= t0]
    check(len(lost_at) == 3 and max(lost_at) < 0.6, f'every other agent noticed within {max(lost_at, default=9):.2f} s')
    check(all(not agents[d].heard()['d2']['fresh'] and agents[d].heard()['d3' if d != 'd3' else 'd1']['fresh'] for d in others),
          "the link table shows d2 lost and the other links alive")
    check(events(rig, 'SIGNAL_LOSS_LAND')['d2'], 'd2 comes down by the firmware signal-loss landing')
    if policy == 'land':
        land = [t - t0 for d in others for t in events(rig, 'LAND')[d]]
        check(len(land) == 3 and max(land) < 0.8, f'the other three land at once (within {max(land, default=9):.2f} s)')
        CTX.run(12.0)
        check(all_down(rig), 'all four landed and disarmed, none disarmed in the air')
    else:
        CTX.run(8.0)
        still = [d for d in others if rig.plants[d].armed and rig.plants[d].p[2] > 0.5]
        drift = max(math.dist(rig.plants[d].p[:2], agents[d].brain.hold_point[:2]) for d in others)
        check(still == others and set(modes(nodes)[d] for d in others) == {'HOLD'},
              f'the other three hover in HOLD ({modes(nodes)})')
        check(drift < 0.15, f'held position within {drift*100:.0f} cm')
        clearance = min(math.hypot(rig.plants[d].p[0] - rig.plants['d2'].p[0], rig.plants[d].p[1] - rig.plants['d2'].p[1])
                        for d in others)
        check(clearance > 0.40, f"nobody hovers over d2's landing spot (closest {clearance:.2f} m sideways)")
        answer = call_service('/mission/land')
        CTX.run(16.0)
        check(answer.success and all_down(rig), f'coordinator LAND plan brings the three down ({answer.message})')
    nodes['logger'].destroy_node()


def scenario_frozen(tmp):
    print('\n== B4. telemetry of d3 freezes (drone link lost) ==')
    nodes = build(tmp)
    rig, agents = nodes['rig'], nodes['agents']
    if not fly_to_circle(nodes):
        return
    t0 = CTX.t
    rig.plants['d3'].frozen = True
    CTX.run(2.0)
    check(modes(nodes)['d3'] == 'EMERGENCY' and 'link' in agents['d3'].brain.emergency_reason,
          f"d3's agent lands its drone: {agents['d3'].brain.emergency_reason}")
    land = [t - t0 for d in IDS for t in events(rig, 'LAND')[d]]
    check(len(land) == len(IDS) and max(land) < 1.6, f'all four got the land command within {max(land, default=9):.2f} s')
    CTX.run(12.0)
    check(all_down(rig), 'all landed and disarmed, none disarmed in the air')
    nodes['logger'].destroy_node()


def scenario_camera(tmp):
    print('\n== B5. camera loses every drone ==')
    nodes = build(tmp)
    rig = nodes['rig']
    if not fly_to_circle(nodes, extra=4.0):
        return
    t0 = CTX.t
    rig.vision_on = False
    CTX.run(1.5)
    land = [t - t0 for d in IDS for t in events(rig, 'LAND')[d]]
    check(len(land) == len(IDS) and max(land) < 0.6, f'every agent lands its own drone within {max(land, default=9):.2f} s')
    CTX.run(25.0)
    check(all_down(rig), 'all landed (camera-free firmware landing) and disarmed, none disarmed in the air')
    nodes['logger'].destroy_node()


def scenario_lossy(tmp):
    print('\n== B6. lossy peer network: 30 % of peer messages lost, 0-80 ms delay ==')
    nodes = build(tmp)
    rig, agents = nodes['rig'], nodes['agents']
    rig.loss, rig.delay = 0.30, 0.08
    for agent in agents.values():
        rig.lossy(agent)
    answer = start(nodes)
    CTX.run(75.0)
    check(answer.success and set(modes(nodes).values()) == {'FLYING'} and not any(events(rig, 'LAND').values()),
          f'no false alarm: all still flying after 75 s ({modes(nodes)})')
    lost = [e for a in agents.values() for _, e in a.brain.events if 'lost' in e]
    check(not lost, f'no peer declared lost ({lost[:2]})')
    wave = rig.history['error'].get('own_circle_wave', [])
    spread = max(s for _, s, _ in rig.plan_clocks)
    check(wave and rms([r[0] for r in wave]) < 0.10 and spread < 0.05,
          f'circle wave RMS {rms([r[0] for r in wave])*100:.1f} cm, plan clocks within {spread*1000:.0f} ms')
    nodes['logger'].destroy_node()


def scenario_clock(tmp):
    print('\n== B7. d4 cannot keep up (strong side wind): the shared plan clock slows the whole wave ==')
    nodes = build(tmp)
    rig, agents = nodes['rig'], nodes['agents']
    if not fly_to_circle(nodes, extra=6.0):
        return
    rig.plants['d4'].bias = (0.9, 0.9)          # m/s^2 gust, beyond what the integral term (4 degrees) holds
    rig.plan_clocks.clear()
    CTX.run(10.0)
    rates = [r for _, _, r in rig.plan_clocks]
    spread = max(s for _, s, _ in rig.plan_clocks)
    lag = max(agents['d4'].brain.lag, 0.0)
    check(min(rates) < 0.95, f'plan clock slowed to {min(rates):.2f}x while d4 lagged (lag now {lag*100:.0f} cm)')
    check(spread < 0.05, f'every agent slowed by the same amount (clocks within {spread*1000:.0f} ms)')
    rig.plants['d4'].bias = (0.0, 0.0)
    CTX.run(12.0)
    rates = [r for _, _, r in rig.plan_clocks[-50:]]
    check(min(rates) > 0.99, 'back to full speed once d4 catches up')
    check(set(modes(nodes).values()) == {'FLYING'}, f'no landing, no HOLD ({modes(nodes)})')
    nodes['logger'].destroy_node()


# ==========================================================================
# Part C: Gazebo backend through gazebo_command
# ==========================================================================
P0 = 101325.0


class GazeboStandIn(fakeros.Node):
    """Kinematic stand-in for Gazebo: body-frame cmd_vel (yaw 0, so body = world),
    IMU and barometer per drone, and a perfect camera."""

    def __init__(self):
        super().__init__('gazebo_stand_in')
        n = len(IDS)
        self.p = {d: [SCALE * (-1.2 + 2.4 * i / (n - 1)), 0.0, 0.0] for i, d in enumerate(IDS)}
        self.v = {d: [0., 0., 0.] for d in IDS}
        self.cmd = {d: (0., 0., 0.) for d in IDS}
        self.enabled = {d: False for d in IDS}
        self.imu_pub, self.pressure_pub = {}, {}
        for i, d in enumerate(IDS, start=1):
            self.create_subscription(Twist, f'/drone_{i}/cmd_vel', lambda m, k=d: self.on_cmd(k, m), 10)
            self.create_subscription(Bool, f'/drone_{i}/enable', lambda m, k=d: self.enabled.__setitem__(k, m.data), 10)
            self.imu_pub[d] = self.create_publisher(Imu, f'/drone_{i}/imu', 10)
            self.pressure_pub[d] = self.create_publisher(FluidPressure, f'/drone_{i}/air_pressure', 10)
        self.state_pub = self.create_publisher(SwarmState, '/swarm/estimated_state', 10)
        self.min_sep = 9.0
        self.create_timer(0.002, self.physics)
        self.create_timer(0.01, self.sensors)
        self.create_timer(0.02, self.camera)

    def on_cmd(self, d, msg):
        self.cmd[d] = (msg.linear.x, msg.linear.y, msg.linear.z)

    def physics(self):
        for d in IDS:
            want = self.cmd[d] if self.enabled[d] else (0., 0., -1.0)
            for k in range(3):
                self.v[d][k] += (want[k] - self.v[d][k]) * 0.002 / 0.15
                self.p[d][k] += self.v[d][k] * 0.002
            if self.p[d][2] <= 0.0:
                self.p[d][2] = 0.0
                self.v[d][2] = max(0.0, self.v[d][2])
        flying = [d for d in IDS if self.p[d][2] > 0.3]
        for i, a in enumerate(flying):
            for b in flying[i + 1:]:
                self.min_sep = min(self.min_sep, math.dist(self.p[a], self.p[b]))

    def sensors(self):
        stamp = self.get_clock().now().to_msg()
        for d in IDS:
            imu = Imu()
            imu.header.stamp = stamp
            imu.orientation.w = 1.0
            self.imu_pub[d].publish(imu)
            pressure = FluidPressure()
            pressure.header.stamp = stamp
            pressure.fluid_pressure = P0 * (1.0 - self.p[d][2] / 44330.0) ** (1.0 / 0.190294957)
            self.pressure_pub[d].publish(pressure)

    def camera(self):
        self.state_pub.publish(new_state(self, {d: {'p': tuple(self.p[d]), 'v': tuple(self.v[d])} for d in IDS}))


def part_c():
    print('\n== C. simulation backend: agents -> gazebo_command (input_mode agents) ==')
    CTX.reset()
    CTX.params = {'swarm_mission': {'architecture': 'hybrid', 'require_onboard_ready': True,
                                    'initial_mission': 'line', 'spacing_scale': SCALE},
                  'gazebo_command_adapter': {'input_mode': 'agents'}}
    for d in IDS:
        CTX.params[f'drone_agent_{d}'] = {'backend': 'gazebo'}
    gz = GazeboStandIn()
    command = GazeboCommand()
    agents = {d: DroneAgent(d) for d in IDS}
    mission = Mission()
    nodes = {'agents': agents}
    CTX.run(3.0)
    check(set(modes(nodes).values()) == {'READY'}, f'agents READY once gazebo_command reports ONBOARD_READY ({modes(nodes)})')
    answer = start(nodes)
    check(answer.success, f'plan started: {answer.message}')
    CTX.run(CIRCLE_AT + 10.0)
    check(set(modes(nodes).values()) == {'FLYING'} and all(gz.p[d][2] > 0.6 for d in IDS) and
          mission.phase == 'circle_wave', f'four Gazebo drones in the circle wave ({modes(nodes)}, {mission.phase})')
    errors = [math.hypot(gz.p[d][0] - agents[d].last_out['target'][0], gz.p[d][1] - agents[d].last_out['target'][1])
              for d in IDS]
    check(max(errors) < 0.08, f'each drone on its own target (worst {max(errors)*100:.1f} cm)')
    agents['d2'].destroy_node()
    t0 = CTX.t
    CTX.run(1.5)
    check(command.landing['d2'].requested, 'gazebo_command lands d2 on its own when its agent goes silent')
    check(all(command.landing[d].requested for d in IDS),
          f"the others agree on LAND and gazebo_command lands them too ({modes(nodes)})")
    CTX.run(15.0)
    check(all(gz.p[d][2] < 0.03 for d in IDS), f'all four on the ground ({[round(gz.p[d][2], 2) for d in IDS]})')
    check(gz.min_sep > 0.5, f'separation never under {gz.min_sep:.2f} m')
    del t0


if __name__ == '__main__':
    part_a()
    with tempfile.TemporaryDirectory() as tmp:
        scenario_nominal(Path(tmp) / 'n')
        scenario_coordinator(Path(tmp) / 'c')
        scenario_agent_stops(Path(tmp) / 'l', 'land')
        scenario_agent_stops(Path(tmp) / 'h', 'hold')
        scenario_frozen(Path(tmp) / 'f')
        scenario_camera(Path(tmp) / 'v')
        scenario_lossy(Path(tmp) / 'x')
        scenario_clock(Path(tmp) / 'k')
    part_c()
    print(f"\n{'ALL CHECKS PASSED' if not check.failed else str(check.failed) + ' CHECK(S) FAILED'}")
    sys.exit(1 if check.failed else 0)
