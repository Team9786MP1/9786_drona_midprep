"""Centralized vs hybrid: the same flights and faults, side by side (offline).

    python3 -I compare_architectures.py <drona_swarm pkg> <drona_interfaces> <custom_msgs> [--out report.md]

Both architectures fly against the same simulated Pluto (closed_loop.py: MagisV2
stick curve, altitude hold, take-off, LAND, signal-loss landing, camera with the
real tracking filter). Every run uses the same timing, so the only difference
is the architecture.

Columns: central | hybrid, on_peer_loss=land (default) | hybrid, on_peer_loss=hold.

Measured for every run, the same way for both architectures:
  error xy / z      RMS distance of each drone from ITS OWN target (central: the
                    mission reference; hybrid: the agent's target from the plan)
  shape error       RMS over drone pairs of |actual distance - target distance|:
                    how well the formation keeps its SHAPE, whatever the timing
  min separation    closest true distance between two airborne drones
  flying after      s from the fault to the first firmware LAND command
  still flying      drones in the air 8 s after the fault
  landed safely     every drone on the ground and disarmed, none disarmed in the air
"""
import math
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import closed_loop as cl                                  # noqa: E402
import test_hybrid as th                                  # noqa: E402
from closed_loop import CTX, call_service, IDS            # noqa: E402
import fakeros                                            # noqa: E402
from drona_swarm.common import reference_dict             # noqa: E402
from drona_swarm import hybrid_core as hc                 # noqa: E402

CIRCLE_AT = th.CIRCLE_AT


class Meter(fakeros.Node):
    """Samples every drone against its own target, 50 Hz, the same way for both."""

    def __init__(self, nodes, hybrid):
        super().__init__('meter')
        self.nodes, self.hybrid = nodes, hybrid
        self.rig = nodes['rig']
        self.samples = []                     # (t, phase, [xy errors], [z errors], shape error)
        self.min_sep = 9.0
        self.create_timer(0.02, self.sample)

    def targets(self):
        if self.hybrid:
            out, phase = {}, None
            for d, agent in self.nodes['agents'].items():
                o = agent.last_out
                if not o or o['mode'] != 'FLYING' or self.rig.silent.get(d) is not None:
                    return None, None
                out[d], phase = o['target'], o['phase']
            return out, phase
        mission = self.rig.statuses.get('mission')
        if self.rig.reference is None or mission is None:
            return None, None
        ref = reference_dict(self.rig.reference)
        return {d: ref[d]['p'] for d in IDS}, mission.phase

    def sample(self):
        plants = self.rig.plants
        flying = [p for p in plants.values() if p.p[2] > p.floor + 0.3]
        for i, a in enumerate(flying):
            for b in flying[i + 1:]:
                self.min_sep = min(self.min_sep, math.dist(a.p, b.p))
        targets, phase = self.targets()
        if targets is None or phase not in hc.FORMATION_PHASES or len(flying) != len(IDS):
            return
        exy = [math.hypot(plants[d].p[0] - targets[d][0], plants[d].p[1] - targets[d][1]) for d in IDS]
        ez = [abs(plants[d].p[2] - targets[d][2]) for d in IDS]
        pairs = [(a, b) for i, a in enumerate(IDS) for b in IDS[i + 1:]]
        shape = math.sqrt(sum((math.dist(plants[a].p, plants[b].p) - math.dist(targets[a], targets[b])) ** 2
                              for a, b in pairs) / len(pairs))
        self.samples.append((fakeros.CTX.t, phase, exy, ez, shape))

    def stats(self, t0=None, t1=None, phase=None):
        rows = [s for s in self.samples if (t0 is None or s[0] >= t0) and (t1 is None or s[0] <= t1)
                and (phase is None or s[1] == phase)]
        if not rows:
            return None
        rms = lambda v: math.sqrt(sum(x * x for x in v) / len(v))
        return {'xy': rms([e for r in rows for e in r[2]]), 'z': rms([e for r in rows for e in r[3]]),
                'shape': rms([r[4] for r in rows]), 'xy_max': max(e for r in rows for e in r[2])}


# --------------------------------------------------------------------------
def build(arch, tmp, policy='land'):
    if arch == 'central':
        nodes = cl.build(tmp)
        nodes['rig'].silent = {}
    else:
        nodes = th.build(tmp, agent_params={'on_peer_loss': policy})
    nodes['meter'] = Meter(nodes, arch != 'central')
    return nodes


def start(nodes):
    CTX.run(3.0)
    for _ in range(40):
        if call_service('/mission/select_line_circle_wave').success:
            return True
        CTX.run(0.1)
    return False


def land_events(rig):
    return [t for p in rig.plants.values() for t, e in p.events if e == 'LAND']


def down(rig):
    return (all(not p.armed and p.p[2] <= p.floor + 1e-6 for p in rig.plants.values()) and
            not any(e == 'DISARM_IN_AIR' for p in rig.plants.values() for _, e in p.events))


def airborne(rig):
    return sum(1 for p in rig.plants.values() if p.armed and p.p[2] > 0.3)


def fault_run(arch, tmp, policy, fault, after=8.0):
    """Fly to the circle wave, apply the fault, report what happened."""
    nodes = build(arch, tmp, policy)
    rig = nodes['rig']
    ok = start(nodes)
    CTX.run(CIRCLE_AT + 10.0)
    t0 = CTX.t
    fault(nodes, arch)
    CTX.run(after)
    lands = [t - t0 for t in land_events(rig) if t >= t0]
    still = airborne(rig)
    if still and arch != 'central' and policy == 'hold' and '/mission/land' in CTX.services:
        call_service('/mission/land')               # operator brings the hovering drones down
    CTX.run(30.0)
    nodes['logger'].destroy_node()
    return {'started': ok, 'flying_after': (min(lands) if lands else None), 'still_flying': still,
            'landed_safely': down(rig), 'min_sep': nodes['meter'].min_sep,
            'during': nodes['meter'].stats(t0, t0 + after)}


# faults ------------------------------------------------------------------
def kill_coordinator(nodes, arch):
    nodes['mission'].destroy_node()


def kill_one_control_process(nodes, arch):
    if arch == 'central':
        nodes['controller'].destroy_node()          # the one controller of every drone
    else:
        th.kill_agent(nodes, 'd2')                  # the controller of d2 only


def freeze_link(nodes, arch):
    nodes['rig'].plants['d3'].frozen = True


def camera_off(nodes, arch):
    nodes['rig'].vision_on = False


# --------------------------------------------------------------------------
def nominal(arch, tmp):
    nodes = build(arch, tmp)
    rig, meter = nodes['rig'], nodes['meter']
    ok = start(nodes)
    CTX.run(75.0)
    answer = call_service('/mission/land')
    CTX.run(16.0)
    nodes['logger'].destroy_node()
    return {'started': ok, 'line': meter.stats(phase='line_wave'), 'circle': meter.stats(phase='circle_wave'),
            'min_sep': meter.min_sep, 'landed_safely': answer.success and down(rig)}


def gust(arch, tmp):
    nodes = build(arch, tmp)
    rig, meter = nodes['rig'], nodes['meter']
    start(nodes)
    CTX.run(CIRCLE_AT + 6.0)
    t0 = CTX.t
    rig.plants['d4'].bias = (0.9, 0.9)
    CTX.run(10.0)
    rig.plants['d4'].bias = (0.0, 0.0)
    during = meter.stats(t0, t0 + 10.0)
    CTX.run(8.0)
    nodes['logger'].destroy_node()
    return {'during': during, 'min_sep': meter.min_sep, 'airborne': airborne(rig)}


def cm(v):
    return '–' if v is None else f'{v * 100:.1f} cm'


def sec(v):
    return 'kept flying' if v is None else f'{v:.2f} s'


def yes(v):
    return 'yes' if v else 'NO'


def main():
    out = None
    if '--out' in sys.argv:
        out = Path(sys.argv[sys.argv.index('--out') + 1])
    cols = [('central', 'land'), ('hybrid', 'land'), ('hybrid', 'hold')]
    head = '| | central | hybrid (on_peer_loss: land) | hybrid (on_peer_loss: hold) |\n|---|---|---|---|'
    lines = []
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        print('nominal flight ...', flush=True)
        nom = {a: nominal(a, tmp / f'n_{a}') for a in ('central', 'hybrid')}
        print('gust on d4 ...', flush=True)
        gst = {a: gust(a, tmp / f'g_{a}') for a in ('central', 'hybrid')}
        faults = [('Mission node stops', kill_coordinator), ('One control process stops (central: controller, hybrid: agent d2)',
                                                             kill_one_control_process),
                  ("d3's Wi-Fi link freezes", freeze_link), ('Camera lost', camera_off)]
        res = {}
        for title, fn in faults:
            print(title + ' ...', flush=True)
            res[title] = {c: fault_run(c[0], tmp / f'{fn.__name__}_{c[0]}_{c[1]}', c[1], fn) for c in cols}

    lines.append('## 1. Normal flight: Task 1 then Task 2, then landing\n')
    lines.append('| | central | hybrid |\n|---|---|---|')
    for label, key in (('line wave', 'line'), ('circle wave', 'circle')):
        c, h = nom['central'][key], nom['hybrid'][key]
        lines.append(f'| {label}: error xy (RMS) | {cm(c and c["xy"])} | {cm(h and h["xy"])} |')
        lines.append(f'| {label}: error z (RMS) | {cm(c and c["z"])} | {cm(h and h["z"])} |')
        lines.append(f'| {label}: shape error (RMS) | {cm(c and c["shape"])} | {cm(h and h["shape"])} |')
    lines.append(f'| min separation | {nom["central"]["min_sep"]:.2f} m | {nom["hybrid"]["min_sep"]:.2f} m |')
    lines.append(f'| landed safely | {yes(nom["central"]["landed_safely"])} | {yes(nom["hybrid"]["landed_safely"])} |')

    lines.append('\n## 2. Gust: d4 pushed off its track for 10 s during the circle wave\n')
    lines.append('| | central | hybrid |\n|---|---|---|')
    c, h = gst['central']['during'], gst['hybrid']['during']
    lines.append(f'| error xy (RMS, all drones) | {cm(c and c["xy"])} | {cm(h and h["xy"])} |')
    lines.append(f'| worst error xy | {cm(c and c["xy_max"])} | {cm(h and h["xy_max"])} |')
    lines.append(f'| shape error (RMS) | {cm(c and c["shape"])} | {cm(h and h["shape"])} |')
    lines.append(f'| min separation | {gst["central"]["min_sep"]:.2f} m | {gst["hybrid"]["min_sep"]:.2f} m |')
    lines.append(f'| drones still flying after | {gst["central"]["airborne"]} | {gst["hybrid"]["airborne"]} |')

    lines.append('\n## 3. Faults during the circle wave\n')
    lines.append(head)
    for title, runs in res.items():
        r = [runs[c] for c in cols]
        lines.append(f'| **{title}** | | | |')
        lines.append('| time until the first land command | ' + ' | '.join(sec(x['flying_after']) for x in r) + ' |')
        lines.append('| drones still flying 8 s later | ' + ' | '.join(str(x['still_flying']) for x in r) + ' |')
        lines.append('| landed safely in the end | ' + ' | '.join(yes(x['landed_safely']) for x in r) + ' |')
        lines.append('| min separation | ' + ' | '.join(f"{x['min_sep']:.2f} m" for x in r) + ' |')
    text = '\n'.join(lines)
    print('\n' + text)
    if out:
        out.write_text('# Centralized vs hybrid (offline, simulated Pluto)\n\n' + text + '\n')
        print(f'\nwritten to {out}')


if __name__ == '__main__':
    main()
