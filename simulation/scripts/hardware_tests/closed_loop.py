"""Closed-loop check of the hardware bridge against a simulated Pluto (test only).

The team's real mission, controller, safety and collision nodes run unchanged.
The plant below imitates the MagisV2 behaviour read from the firmware source:
angle-mode stick curve, head-free frame, altitude-hold climb-rate stick with its
dead band, and the take-off / land commands. It is a plausibility model, not a
validated model of a Pluto.
"""
import json
import math
import numpy as np
import random
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fakeros                                            # noqa: E402
from fakeros import CTX, call_service                     # noqa: E402

PKG, IFACES, CUSTOM = sys.argv[1], sys.argv[2], sys.argv[3]
fakeros.load_interfaces('drona_interfaces', IFACES)
fakeros.load_interfaces('custom_msgs', CUSTOM)
sys.path.insert(0, PKG)

from custom_msgs.msg import PlutoMsg                      # noqa: E402
from custom_msgs.srv import PlutoPilot                    # noqa: E402
from drona_interfaces.msg import SwarmState, SafetyStatus, MissionStatus  # noqa: E402
from drona_swarm import core                              # noqa: E402
from drona_swarm.common import new_state, state_dict, reference_dict  # noqa: E402
from drona_swarm.mission import Mission                   # noqa: E402
from drona_swarm.controller import Controller             # noqa: E402
from drona_swarm.safety import Safety                     # noqa: E402
from drona_swarm.collision_monitor import CollisionMonitor  # noqa: E402
from drona_swarm.pluto_bridge import PlutoBridge          # noqa: E402
from drona_swarm.flight_logger import FlightLogger        # noqa: E402
from drona_swarm.positioning_adapter import DroneTrack, TRACK_DEFAULTS  # noqa: E402
from drona_swarm import positioning_adapter as pa         # noqa: E402

IDS = core.IDS
G = 9.80665
SCALE = 0.8          # launch pads and line slots 0.64 m apart, 0.30 m inside the 1.26 m limit
fakeros.Logger.echo = '-v' in sys.argv


def firmware_tilt_decideg(stick):
    """Independent re-statement of rc_curves.cpp + pidRewrite (C integer maths)."""
    offset = min(500, abs(stick - 1500))
    lookup = [int((2500 + 65 * (i * i - 25)) * i * 90 / 2500) for i in range(7)]
    k = min(5, offset // 100)
    rc = lookup[k] + (offset - k * 100) * (lookup[k + 1] - lookup[k]) // 100
    return math.copysign(min(200, 2 * rc), stick - 1500)


class PlutoPlant:
    def __init__(self, drone_id, index, start, yaw, bias):
        self.id, self.index = drone_id, index
        self.p, self.v = list(start), [0., 0., 0.]
        self.floor = start[2]
        self.yaw = yaw                    # true nose direction at arming
        self.bias = bias                  # constant disturbance acceleration (trim error), m/s^2
        self.tilt = [0., 0.]              # forward, right [rad]
        self.armed = False
        self.landing = False
        self.takeoff_target = None
        self.hold = None
        self.vz_set = 0.
        self.msg = None
        self.events = []
        self.frozen = False
        self.rng = random.Random(index)

    def on_command(self, msg):
        self.msg = msg
        if msg.command_type == 1 and msg.rc_aux4 >= 1300 and not self.armed and not getattr(self, 'refuses_to_arm', False):
            self.armed, self.landing = True, False
            self.takeoff_target = self.p[2] + 1.20
            self.hold = None
            self.events.append((CTX.t, 'TAKEOFF'))
        elif msg.command_type == 2 and self.armed and not self.landing:
            self.landing = True
            self.events.append((CTX.t, 'LAND'))

    def step(self, dt):
        msg = self.msg
        if msg is None:
            return
        airborne = self.p[2] > self.floor + 0.02
        if self.armed and msg.rc_aux4 < 1300:
            self.armed = False
            self.events.append((CTX.t, 'DISARM_IN_AIR' if self.p[2] > self.floor + 0.08 else 'DISARM'))
        if not self.armed:
            self.landing, self.takeoff_target = False, None
            self.v = [0., 0., min(0., self.v[2]) - (G * dt if airborne else 0.)]
            self.p[2] = max(self.floor, self.p[2] + self.v[2] * dt)
            if not airborne:
                self.v[2] = 0.
            return
        offset = msg.rc_throttle - 1500
        if self.landing:
            vz_set = -0.50
        elif abs(offset) > 40:
            vz_set = max(-1.0, min(1.2, int(offset / 4) / 100.0))
            self.takeoff_target, self.hold = None, None
        elif self.takeoff_target is not None:
            vz_set = max(-0.6, min(0.6, 1.5 * (self.takeoff_target - self.p[2])))
        else:
            if self.hold is None:
                self.hold = self.p[2]
            vz_set = max(-0.3, min(0.3, 2.0 * (self.hold - self.p[2])))
        self.v[2] += (vz_set - self.v[2]) * dt / 0.25
        self.p[2] += self.v[2] * dt
        if self.p[2] <= self.floor:
            self.p[2], self.v = self.floor, [0., 0., 0.]
            if self.landing:
                self.armed = self.landing = False
                self.events.append((CTX.t, 'LANDED_DISARMED'))
            return
        want = [math.radians(firmware_tilt_decideg(msg.rc_pitch) / 10.),
                math.radians(firmware_tilt_decideg(msg.rc_roll) / 10.)]
        for k in (0, 1):
            self.tilt[k] += (want[k] - self.tilt[k]) * dt / self.tilt_tau
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        forward, right = G * math.tan(self.tilt[0]), G * math.tan(self.tilt[1])
        ax = forward * c + right * s + self.bias[0] - 0.35 * self.v[0]
        ay = forward * s - right * c + self.bias[1] - 0.35 * self.v[1]
        self.v[0] += ax * dt
        self.v[1] += ay * dt
        self.p[0] += self.v[0] * dt
        self.p[1] += self.v[1] * dt

    def telemetry(self):
        request = PlutoPilot.Request()
        if not self.frozen:
            self.last = (int(round(math.degrees(self.tilt[1]))), int(round(math.degrees(self.tilt[0]))),
                         float(self.rng.randint(-8, 8)), float(self.rng.randint(-8, 8)),
                         float(500 + self.rng.randint(-6, 6)), float(round(self.p[2] * 10, 1)))
        request.roll, request.pitch, request.yaw = self.last[0], self.last[1], 90
        request.acc_x, request.acc_y, request.acc_z = self.last[2], self.last[3], self.last[4]
        request.alt, request.battery, request.rssi = self.last[5], 0.3, 0
        return request


class Rig(fakeros.Node):
    """Plant, camera (noisy, delayed, 30 Hz) and tracking filter in one test node."""

    def __init__(self, yaw_error_deg=6.0, bias=0.25, starts=None, latency=0.06, tilt_tau=0.12, xy_noise=0.01, publish_yaw=False,
                 view=None, track_params=None):
        super().__init__('test_rig')
        self.latency, self.xy_noise = latency, xy_noise
        n = len(IDS)
        starts = starts or [(SCALE * (-1.2 + 2.4 * i / (n - 1)), 0.0, 0.023) for i in range(n)]
        rng = random.Random(7)
        self.plants = {}
        for i, d in enumerate(IDS, start=1):
            angle = rng.uniform(0, 2 * math.pi)
            plant = PlutoPlant(d, i, starts[i - 1], math.radians(rng.uniform(-yaw_error_deg, yaw_error_deg)),
                               (bias * math.cos(angle), bias * math.sin(angle)))
            plant.tilt_tau = tilt_tau
            self.plants[d] = plant
            self.create_subscription(PlutoMsg, f'/drone_{i}/drone_command', plant.on_command, 10)
        self.tracks = {d: DroneTrack(dict(TRACK_DEFAULTS, **(track_params or {}))) for d in IDS}
        self.view = view                  # None, or f(point) -> True while the camera can see a tag there
        self.unseen = 0                   # camera frames in which an airborne drone was outside the image
        self.extent = [0., 0., 0.]        # largest |x|, |y| and z reached in the air
        self.frames = []
        self.vision_on = True
        self.noise = random.Random(11)
        self.state_pub = self.create_publisher(SwarmState, '/swarm/estimated_state', 10)
        self.statuses = {}
        self.create_subscription(SafetyStatus, '/swarm/safety_status', lambda m: self.statuses.__setitem__('safety', m), 10)
        self.create_subscription(SafetyStatus, '/swarm/onboard_landing_status', lambda m: self.statuses.__setitem__('onboard', m), 10)
        self.create_subscription(MissionStatus, '/swarm/mission_status', lambda m: self.statuses.__setitem__('mission', m), 10)
        self.reference = None
        from drona_interfaces.msg import SwarmReference
        self.create_subscription(SwarmReference, '/swarm/reference', lambda m: setattr(self, 'reference', m), 10)
        self.history = {'onboard': [], 'error': {}, 'min_sep': 9., 'tilt': 0., 'phases': []}
        self.create_timer(0.002, self.physics)
        self.create_timer(0.01, self.send_telemetry)
        self.create_timer(1 / 30., self.camera)
        self.create_timer(0.02, self.publish_estimate)
        self.create_timer(0.05, self.record)
        if publish_yaw:
            from std_msgs.msg import String
            yaw_pub = self.create_publisher(String, '/vision/drone_yaw', 10)
            self.create_timer(0.02, lambda: yaw_pub.publish(String(data=json.dumps(
                {d: p.yaw + self.noise.gauss(0, math.radians(1.0)) for d, p in self.plants.items()}))))

    def physics(self):
        for plant in self.plants.values():
            plant.step(0.002)

    def send_telemetry(self):
        for d, plant in self.plants.items():
            kind, callback = CTX.services[f'/drone_{plant.index}/pluto_service']
            callback(plant.telemetry(), kind.Response())

    def camera(self):
        self.frames.append((CTX.t, {d: tuple(p.p) for d, p in self.plants.items()}))
        while self.frames and CTX.t - self.frames[0][0] >= self.latency:      # camera latency
            t, points = self.frames.pop(0)
            if not self.vision_on:
                continue
            for d, p in points.items():
                if p[2] > 0.15:
                    self.extent = [max(self.extent[0], abs(p[0])), max(self.extent[1], abs(p[1])), max(self.extent[2], p[2])]
                if self.view is not None and not self.view(p):
                    self.unseen += p[2] > 0.15
                    continue
                measured = (p[0] + self.noise.gauss(0, self.xy_noise), p[1] + self.noise.gauss(0, self.xy_noise),
                            p[2] + self.noise.gauss(0, .03))
                self.tracks[d].measure(measured, t, quality=1.0)

    def publish_estimate(self):
        bounds = ((-1.5, 1.5), (-1.5, 1.5), (-0.1, 3.05))
        self.state_pub.publish(new_state(self, {d: tr.state(CTX.t, bounds) for d, tr in self.tracks.items()}))

    def record(self):
        onboard = self.statuses.get('onboard')
        if onboard and (not self.history['onboard'] or self.history['onboard'][-1][1] != onboard.mode):
            self.history['onboard'].append((round(CTX.t - 1000, 2), onboard.mode))
        mission = self.statuses.get('mission')
        phase = mission.phase if mission else None
        if phase and (not self.history['phases'] or self.history['phases'][-1] != phase):
            self.history['phases'].append(phase)
        flying = [p for p in self.plants.values() if p.p[2] > p.floor + 0.3]
        for i, a in enumerate(flying):
            self.history['tilt'] = max(self.history['tilt'], abs(a.tilt[0]), abs(a.tilt[1]))
            for b in flying[i + 1:]:
                self.history['min_sep'] = min(self.history['min_sep'], math.dist(a.p, b.p))
        if self.reference is not None and phase:
            ref = reference_dict(self.reference)
            for d, plant in self.plants.items():
                if d in ref and plant.armed:
                    e = [plant.p[k] - ref[d]['p'][k] for k in range(3)]
                    self.history['error'].setdefault(phase, []).append((math.hypot(e[0], e[1]), abs(e[2])))


def build(log_dir, bridge_params=None, mission_params=None, limits=None, **rig_args):
    CTX.reset()
    CTX.params = {'swarm_mission': dict({'require_onboard_ready': True, 'initial_mission': 'line', 'spacing_scale': SCALE},
                                        **(mission_params or {}), **(limits or {})),
                  'swarm_safety': dict(limits or {}),
                  'pluto_bridge': dict(bridge_params or {}),
                  'flight_logger': {'log_dir': str(log_dir), 'source': 'hardware', 'rate_hz': 20}}
    nodes = {'bridge': PlutoBridge(), 'rig': Rig(**rig_args), 'mission': Mission(),
             'controller': Controller(), 'safety': Safety(), 'collision': CollisionMonitor(),
             'logger': FlightLogger()}
    return nodes


def rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else float('nan')


def report(rig, title):
    print(f'  {title}')
    for phase, rows in rig.history['error'].items():
        print(f'    {phase:16s} rms xy {rms([r[0] for r in rows])*100:5.1f} cm   rms z {rms([r[1] for r in rows])*100:5.1f} cm'
              f'   max xy {max(r[0] for r in rows)*100:5.1f} cm')
    print(f"    min separation {rig.history['min_sep']:.3f} m   max tilt {math.degrees(rig.history['tilt']):.1f} deg")
    print(f"    onboard modes {rig.history['onboard']}")
    for plant in rig.plants.values():
        print(f'    {plant.id} events {[(round(t - 1000, 2), e) for t, e in plant.events]}')


def check(condition, text):
    print(f"  {'PASS' if condition else 'FAIL'}  {text}")
    if not condition:
        check.failed += 1


check.failed = 0


def scenario_nominal(tmp):
    print('\n== 1. line wave then circle wave, normal landing, second take-off ==')
    nodes = build(tmp)
    rig, bridge = nodes['rig'], nodes['bridge']
    CTX.run(3.0)
    check(rig.statuses['onboard'].mode == 'ONBOARD_READY', 'bridge reports ONBOARD_READY before flight')
    check(all(p.msg.rc_aux4 == 1200 and p.msg.command_type == 0 for p in rig.plants.values()),
          'drones are held disarmed before a mission starts')
    answer = call_service('/mission/select_line_circle_wave')
    check(answer.success, f'mission accepted: {answer.message}')
    CTX.run(75.0)
    check(bridge.emergency_reason is None, f'no emergency during the mission ({bridge.emergency_reason})')
    check(all(sum(1 for _, e in p.events if e == 'TAKEOFF') == 1 for p in rig.plants.values()),
          'each drone received exactly one take-off command')
    check('circle_wave' in rig.history['phases'], f"reached circle_wave (phases {rig.history['phases']})")
    wave = rig.history['error'].get('circle_wave', [])
    line = rig.history['error'].get('line_wave', [])
    check(wave and rms([r[0] for r in wave]) < 0.10, 'circle wave horizontal RMS error under 10 cm')
    check(wave and rms([r[1] for r in wave]) < 0.08, 'circle wave vertical RMS error under 8 cm')
    check(line and rms([r[0] for r in line]) < 0.10, 'line wave horizontal RMS error under 10 cm')
    check(rig.history['min_sep'] > 0.50, 'true separation stayed above 0.50 m')
    answer = call_service('/mission/land')
    check(answer.success, f'landing accepted: {answer.message}')
    CTX.run(16.0)
    check(all(not p.armed and p.p[2] <= p.floor + 1e-6 for p in rig.plants.values()),
          'all drones on the ground and disarmed after landing')
    check(not any(e == 'DISARM_IN_AIR' for p in rig.plants.values() for _, e in p.events),
          'no drone was disarmed in the air')
    check(bridge.emergency_reason is None and rig.statuses['onboard'].mode == 'ONBOARD_READY',
          'bridge is back to ONBOARD_READY (no emergency latched by a normal landing)')
    report(rig, 'nominal flight')
    for _ in range(20):          # the mission refuses a start while ground noise puts an estimate below z = 0
        answer = call_service('/mission/select_circle', data=True)
        if answer.success or 'separation' in answer.message or 'within' in answer.message:
            break
        CTX.run(0.1)
    CTX.run(10.0)
    if answer.success:
        check(all(p.armed and p.p[2] > 0.8 for p in rig.plants.values()), f'second mission takes off again ({answer.message})')
    else:
        # Where the drones come down depends on the ring speed. From some landing
        # spots the move to the ring passes two drones too close: the preflight
        # refuses and nothing arms. Move the drones to the pads and start again.
        check(('separation' in answer.message or 'within' in answer.message) and
              not any(p.armed for p in rig.plants.values()),
              f'second mission from the landing spots refused by the preflight, nothing armed ({answer.message})')
    nodes['logger'].destroy_node()
    folder = next(Path(tmp).glob('hardware_*'))
    summary = json.loads((folder / 'summary.json').read_text())
    rows = (folder / 'samples.csv').read_text().splitlines()
    events = (folder / 'events.csv').read_text().splitlines()
    check(len(rows) > 5000 and len(events) > 10, f'logger wrote {len(rows)} sample rows and {len(events)} events')
    check('circle_wave' in summary['phases'] and summary['minimum_separation'] is not None,
          'logger summary has per-phase statistics and minimum separation')
    wave_summary = summary['phases']['circle_wave']
    print('    logger circle_wave:', {k: (round(v, 4) if isinstance(v, float) else v)
                                      for k, v in wave_summary.items() if k != 'drones'},
          {d: round(s['rmse_3d_m'], 3) for d, s in wave_summary['drones'].items()})
    return rig


def scenario_fault(tmp, title, fault, expect_reason, detect_within=1.0):
    print(f'\n== {title} ==')
    nodes = build(tmp)
    rig, bridge = nodes['rig'], nodes['bridge']
    CTX.run(3.0)
    call_service('/mission/select_line_circle_wave')
    CTX.run(20.0)
    check(all(p.armed and p.p[2] > 0.8 for p in rig.plants.values()), 'airborne before the fault')
    fault(nodes)
    t0 = CTX.t
    CTX.run(1.5)
    check(bridge.emergency_reason is not None and expect_reason in bridge.emergency_reason,
          f'emergency latched: {bridge.emergency_reason}')
    land_times = [t - t0 for p in rig.plants.values() for t, e in p.events if e == 'LAND']
    check(len(land_times) == len(IDS) and max(land_times) < detect_within,
          f'every drone got the firmware land command within {max(land_times, default=9):.2f} s')
    CTX.run(12.0)
    check(all(not p.armed and p.p[2] <= p.floor + 1e-6 for p in rig.plants.values()), 'all drones landed and disarmed')
    check(not any(e == 'DISARM_IN_AIR' for p in rig.plants.values() for _, e in p.events), 'no drone was disarmed in the air')
    modes = [m for _, m in rig.history['onboard']]
    check('ONBOARD_LANDING' in modes and modes[-1] == 'ONBOARD_LANDED', f'status went LANDING -> LANDED ({modes})')
    check(rig.statuses['mission'].phase == 'emergency_landing', 'mission latched emergency_landing')
    answer = call_service('/mission/select_line_circle_wave')
    CTX.run(3.0)
    check(not answer.success and not any(p.armed for p in rig.plants.values()), 'a new mission is refused after an emergency')
    nodes['logger'].destroy_node()


def scenario_not_ready(tmp):
    print('\n== 5. one drone has no live telemetry: no take-off ==')
    nodes = build(tmp)
    rig = nodes['rig']
    rig.plants[IDS[2]].frozen = True
    rig.plants[IDS[2]].last = (0, 0, 0., 0., 500., 0.2)
    CTX.run(3.0)
    check(rig.statuses['onboard'].mode == 'ONBOARD_NOT_READY', f"status ONBOARD_NOT_READY: {rig.statuses['onboard'].reason}")
    answer = call_service('/mission/select_line_circle_wave')
    CTX.run(3.0)
    check(not answer.success and not any(p.armed for p in rig.plants.values()), f'start refused: {answer.message}')
    nodes['logger'].destroy_node()


def scenario_watchdog(tmp):
    print('\n== 6. optional heartbeat for the PlutoPilot.cpp watchdog ==')
    nodes = build(tmp, bridge_params={'dev_watchdog': True})
    rig = nodes['rig']
    seen = []
    rig.create_subscription(PlutoMsg, '/drone_1/drone_command', lambda m: seen.append((CTX.t, m.rc_aux2)), 10)
    CTX.run(3.0)
    call_service('/mission/select_line_circle_wave')
    CTX.run(10.0)
    flips = [t for (t, a), (_, b) in zip(seen[1:], seen[:-1]) if a != b and t > 1005]
    gaps = [b - a for a, b in zip(flips, flips[1:])]
    check(set(a for _, a in seen if _ > 1005) == {1470, 1530} and gaps and 0.15 < min(gaps) and max(gaps) < 0.3,
          f'AUX2 flips between 1470 and 1530 every {min(gaps):.2f}-{max(gaps):.2f} s while commands are fresh')
    nodes['safety'].destroy_node()
    before = len(flips)
    seen.clear()
    CTX.run(2.0)
    late = [t for (t, a), (_, b) in zip(seen[1:], seen[:-1]) if a != b and t > CTX.t - 1.4]
    check(not late, 'the flips stop when the safe command stream stops')
    nodes['logger'].destroy_node()


def scenario_vision_yaw(tmp):
    print('\n== 7. drones placed facing anywhere, arm_yaw_source: vision ==')
    nodes = build(tmp, bridge_params={'arm_yaw_source': 'vision'}, yaw_error_deg=170.0, publish_yaw=True)
    rig, bridge = nodes['rig'], nodes['bridge']
    CTX.run(3.0)
    for _ in range(40):
        answer = call_service('/mission/select_line_circle_wave')
        if answer.success:
            break
        CTX.run(0.1)
    CTX.run(60.0)
    wave = rig.history['error'].get('circle_wave', [])
    spread = [round(math.degrees(p.yaw)) for p in rig.plants.values()]
    check(bridge.emergency_reason is None and wave and rms([r[0] for r in wave]) < 0.05,
          f'true headings {spread} deg: circle wave horizontal RMS {rms([r[0] for r in wave])*100:.1f} cm')
    check(all(abs(bridge.links[d].arm_yaw - rig.plants[d].yaw) < math.radians(4) for d in IDS),
          'the bridge took each heading from /vision/drone_yaw at take-off')
    nodes['logger'].destroy_node()


def scenario_no_liftoff(tmp):
    print('\n== 8. one drone refuses to arm at take-off ==')
    nodes = build(tmp)
    rig, bridge = nodes['rig'], nodes['bridge']
    rig.plants[IDS[1]].refuses_to_arm = True
    CTX.run(3.0)
    for _ in range(40):
        if call_service('/mission/select_line_circle_wave').success:
            break
        CTX.run(0.1)
    CTX.run(4.0)
    check(bridge.emergency_reason == f'{IDS[1]} did not lift off', f'flight aborted: {bridge.emergency_reason}')
    CTX.run(8.0)
    check(all(not p.armed and p.p[2] <= p.floor + 1e-6 for p in rig.plants.values()) and
          not any(e == 'DISARM_IN_AIR' for p in rig.plants.values() for _, e in p.events),
          'the three drones that did take off were landed by the firmware and then disarmed')
    nodes['logger'].destroy_node()


def scenario_bridge_fault(tmp, title, break_it):
    print(f'\n== {title} ==')
    nodes = build(tmp)
    rig, bridge = nodes['rig'], nodes['bridge']
    CTX.run(3.0)
    for _ in range(40):
        if call_service('/mission/select_line_circle_wave').success:
            break
        CTX.run(0.1)
    CTX.run(15.0)
    check(all(p.armed and p.p[2] > 0.8 for p in rig.plants.values()), 'airborne before the fault')
    t0 = CTX.t
    break_it(nodes)
    CTX.run(8.0)
    land = [t - t0 for p in rig.plants.values() for t, e in p.events if e == 'LAND']
    check(len(land) == len(IDS) and max(land) < 0.5, f'every drone got the land command within {max(land, default=9):.2f} s')
    check(all(not p.armed and p.p[2] <= p.floor + 1e-6 for p in rig.plants.values()) and
          not any(e == 'DISARM_IN_AIR' for p in rig.plants.values() for _, e in p.events), 'all drones landed; none disarmed in the air')
    last = {d: p.msg for d, p in rig.plants.items()}
    check(all(m.rc_roll == 1500 and m.rc_pitch == 1500 for m in last.values()), 'the last sticks left with plutonode are level')
    nodes['logger'].destroy_node()


def c920_view(camera_height, marker_size, marker_height, long_side='x'):
    """True while a tag at the given drone position is wholly inside the placeholder-lens webcam image."""
    K, (R, T) = pa.nominal_c920(1280, 720), pa.downward_pose(camera_height, long_side)

    def visible(p):
        c = R.T @ (np.array([p[0], p[1], p[2] + marker_height]) - T)
        if c[2] <= 0.2:
            return False
        u, v = K[0, 0] * c[0] / c[2] + K[0, 2], K[1, 1] * c[1] / c[2] + K[1, 2]
        margin = 0.7071 * K[0, 0] * marker_size / c[2] + 6.0
        return margin <= u <= 1280 - margin and margin <= v <= 720 - margin
    return visible


def scenario_c920(tmp, config):
    """The flight area against what one webcam with the placeholder lens really sees."""
    import yaml
    cfg = yaml.safe_load(Path(config).read_text())
    pos, mission = cfg['positioning'], cfg['mission']
    height = float(pos['camera_T'][2])
    view = c920_view(height, float(pos['marker_size_m']), float(pos['marker_height_m']))
    track = {'ok_timeout_s': float(pos['ok_timeout_s']), 'lost_timeout_s': float(pos['lost_timeout_s'])}
    latency = float(pos['assumed_latency_s'])
    shape = {k: float(mission[k]) for k in ('altitude', 'spacing_scale', 'circle_radius', 'wave_amplitude') if k in mission}
    limits = {'xy_limit': float(mission['xy_limit']), 'z_limit': float(mission['z_limit'])}
    pads = [(float(mission.get('spacing_scale', 1.0)) * (-1.2 + 2.4 * i / (len(IDS) - 1)), 0.0, 0.023) for i in range(len(IDS))]
    print(f'\n== 11. one webcam ( placeholder lens ) {height:.1f} m above the arena: a drone outside the image is not tracked ==')
    print(f'  mission settings of hardware.yaml: {shape}, limits {limits}')
    nodes = build(Path(tmp) / 'fits', mission_params=shape, limits=limits, view=view, track_params=track,
                  latency=latency, starts=pads)
    rig, bridge = nodes['rig'], nodes['bridge']
    CTX.run(3.0)
    answer = call_service('/mission/select_line_circle_wave')
    check(answer.success, f'mission accepted: {answer.message}')
    CTX.run(75.0)
    wave = rig.history['error'].get('circle_wave', [])
    check(bridge.emergency_reason is None and 'circle_wave' in rig.history['phases'],
          f'line wave and circle wave flown with no emergency ({bridge.emergency_reason})')
    check(rig.unseen == 0, f'every drone stayed inside the image for the whole flight ({rig.unseen} frames outside)')
    check(wave and rms([r[0] for r in wave]) < 0.10 and rig.history['min_sep'] > 0.50,
          f"circle wave RMS error {rms([r[0] for r in wave])*100:.1f} cm, separation never under {rig.history['min_sep']:.2f} m")
    ex, ey, ez = rig.extent
    envelope = (float(pos['envelope_x']) or limits['xy_limit'], float(pos['envelope_y']) or limits['xy_limit'])
    # The flight itself stays inside the checked area; the firmware take-off of this
    # model climbs to about 1.2 m and the outer drones drift a few cm sideways
    # before the bridge takes over, which may go a little past it. What matters is
    # that every tag stayed in the picture (checked above).
    inside = ex < envelope[0] + 0.06 and ey < envelope[1] and ez < float(pos['envelope_z_max']) + 0.15
    check(inside, f'reached +-{ex:.2f} m in X, +-{ey:.2f} m in Y, {ez:.2f} m high (take-off included): within '
                  f"6 cm in X and 15 cm in height of the checked area (+-{envelope[0]:.2f}, +-{envelope[1]:.2f}, "
                  f"{float(pos['envelope_z_max']):.2f})")
    call_service('/mission/land')
    CTX.run(16.0)
    check(all(not p.armed and p.p[2] <= p.floor + 1e-6 for p in rig.plants.values()), 'landed and disarmed')
    nodes['logger'].destroy_node()

    print('  the same camera with the simulation ring (0.76 m, 1.10 m altitude), coverage check ignored:')
    nodes = build(Path(tmp) / 'outside', mission_params={'spacing_scale': shape.get('spacing_scale', SCALE)}, limits=limits,
                  view=view, track_params=track, latency=latency, starts=pads)
    rig, bridge = nodes['rig'], nodes['bridge']
    CTX.run(3.0)
    answer = call_service('/mission/select_line_circle_wave')
    CTX.run(75.0)
    check(answer.success and rig.unseen > 0 and bridge.emergency_reason is not None,
          f'drones leave the image ({rig.unseen} frames) and the flight ends in an emergency landing: {bridge.emergency_reason}')
    check(all(not p.armed and p.p[2] <= p.floor + 1e-6 for p in rig.plants.values()) and
          not any(e == 'DISARM_IN_AIR' for p in rig.plants.values() for _, e in p.events),
          'all four still come down and are disarmed on the ground, none disarmed in the air')
    print(f"    phases {rig.history['phases']}; min separation {rig.history['min_sep']:.2f} m; "
          f"final positions {[(round(p.p[0], 2), round(p.p[1], 2)) for p in rig.plants.values()]}")
    nodes['logger'].destroy_node()


def break_step(nodes):
    def boom(*a, **k):
        raise RuntimeError('injected fault')
    nodes['bridge'].publish_status = boom


def shut_down(nodes):
    nodes['bridge'].land_now('pluto_bridge is shutting down', pause=0.0)
    nodes['bridge'].destroy_node()


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as tmp:
        scenario_nominal(Path(tmp) / 'a')
        scenario_bridge_fault(Path(tmp) / 'i', '9. an unexpected error inside the bridge loop', break_step)
        scenario_bridge_fault(Path(tmp) / 'j', '10. the bridge is shut down in flight (Ctrl+C)', shut_down)
        scenario_no_liftoff(Path(tmp) / 'h')
        scenario_vision_yaw(Path(tmp) / 'g')
        scenario_fault(Path(tmp) / 'b', '2. camera loses every drone in flight',
                       lambda n: setattr(n['rig'], 'vision_on', False), 'vision lost')
        scenario_fault(Path(tmp) / 'c', '3. safety node dies in flight',
                       lambda n: n['safety'].destroy_node(), 'stream lost')
        scenario_fault(Path(tmp) / 'd', '4. telemetry of one drone freezes in flight',
                       lambda n: setattr(n['rig'].plants[IDS[1]], 'frozen', True), 'drone link lost', detect_within=1.3)
        scenario_not_ready(Path(tmp) / 'e')
        scenario_watchdog(Path(tmp) / 'f')
        CONFIG = Path(PKG) / 'config/hardware.yaml'
        if CONFIG.exists():
            scenario_c920(Path(tmp) / 'k', CONFIG)
        else:
            print(f'\n(no {CONFIG}: webcam coverage scenario skipped)')


def stress(title, bridge_params=None, **rig_args):
    with tempfile.TemporaryDirectory() as tmp:
        nodes = build(tmp, bridge_params=bridge_params, **rig_args)
        rig = nodes['rig']
        CTX.run(3.0)
        for _ in range(40):
            answer = call_service('/mission/select_line_circle_wave')
            if answer.success:
                break
            CTX.run(0.1)
        if not answer.success:
            print(f'  {title:58s} start refused: {answer.message} | onboard {rig.statuses["onboard"].mode}')
        CTX.run(75.0)
        wave, line = rig.history['error'].get('circle_wave', []), rig.history['error'].get('line_wave', [])
        print(f"  {title:58s} line xy {rms([r[0] for r in line])*100:5.1f} cm | circle xy {rms([r[0] for r in wave])*100:5.1f} cm"
              f" z {rms([r[1] for r in wave])*100:4.1f} cm | min sep {rig.history['min_sep']:.2f} m | emergency: {nodes['bridge'].emergency_reason}")
        nodes['logger'].destroy_node()


if __name__ == '__main__' and '--stress' in sys.argv:
    print('\n== informational: sensitivity of the simulated flight (not pass/fail) ==')
    import itertools
    gains = [dict(zip(('kv_xy', 'ki_xy'), g)) for g in ((2.0, 0.6), (1.5, 1.0), (1.2, 0.4))] if '--gains' in sys.argv else [None]
    for g in gains:
        print(' gains', g or 'defaults')
        stress('trim 0.25 m/s^2, yaw error <= 6 deg', bridge_params=g)
        stress('trim 0.5 m/s^2 (about 3 deg)', bridge_params=g, bias=0.5)
        stress('camera latency 120 ms, noise 2 cm', bridge_params=g, latency=0.12, xy_noise=0.02)
        stress('slow attitude response (0.25 s)', bridge_params=g, tilt_tau=0.25)
        stress('yaw at arming wrong by up to 20 deg', bridge_params=g, yaw_error_deg=20.0)
    stress('no integral term (ki_xy = 0)', bridge_params={'ki_xy': 0.0})

if __name__ == '__main__':
    print(f"\n{'ALL CHECKS PASSED' if not check.failed else str(check.failed) + ' CHECK(S) FAILED'}")
    sys.exit(1 if check.failed else 0)
