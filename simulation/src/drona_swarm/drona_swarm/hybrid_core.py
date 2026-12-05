"""ROS-independent logic of the hybrid architecture (unit-testable).

    coordinator (mission node)    sends a MissionPlan once per command and a
                                  5 Hz heartbeat; not needed once the drones fly
    drone agents (one per drone)  each flies its own slot of the plan, shares a
                                  PeerState with every other agent (peer to peer,
                                  no master) and agrees with them on HOLD / LAND
    firmware                      lands a drone whose link goes silent

Why an agent can fly without the coordinator: the formation reference is a pure
function of time (core.line_circle_reference, core.staged_reference,
core.land_reference). Every agent given the same plan computes the same swarm
reference and takes its own slot.

Shared plan clock (distributed average consensus, after Tolstaya et al.,
CoRL 2019, and Xiao et al. 2007): every agent shares how far it lags behind its
own reference and its plan time. All agents slow the plan clock by the same
rule from the largest shared lag, and pull their clock towards the average of
the others, so a drone that cannot keep up slows the whole wave instead of
breaking the formation.

What the drones cannot do: know their own X/Y. Position comes only from the
overhead camera, so if the camera is lost every agent lands.

Agreement rule: every agent follows the strictest intent it hears from any live
agent flying the same plan: LAND > HOLD > NONE. HOLD and LAND are latched, so
the swarm only ever gets more cautious until the coordinator sends a new HOLD or
LAND plan (which clears a HOLD, never a LAND).
"""
import math

from .core import (clamp_norm, control_velocity_limited, in_arena, land_reference,
                   line_circle_reference, slew_velocity, staged_reference)

NONE, HOLD, LAND = 'NONE', 'HOLD', 'LAND'
RANK = {NONE: 0, HOLD: 1, LAND: 2}
FLY_KINDS = ('line', 'circle', 'circle_rotating_wave', 'circle_orbit', 'line_circle_wave')
COMMANDS = ('IDLE', 'FLY', 'HOLD', 'LAND')

# Brain states (where the drone is) and the modes it reports to its peers.
GROUND, AIR, EMERGENCY = 'GROUND', 'AIR', 'EMERGENCY'

# Actions the brain asks its backend (Pluto link or Gazebo) to carry out.
A_IDLE = 'IDLE'              # on the ground, motors off
A_TAKEOFF = 'TAKEOFF'        # start of a flight (Pluto: firmware take-off command)
A_FLY = 'FLY'                # follow the velocity
A_HOLD = 'HOLD'              # follow the velocity (position hold computed by the brain)
A_TOUCHDOWN = 'TOUCHDOWN'    # end of a controlled landing (Pluto: firmware land, then disarm)
A_EMERGENCY = 'EMERGENCY'    # land in place now (Pluto: firmware land; Gazebo: on-board landing)

AGENT_DEFAULTS = {
    'peer_timeout': 0.50,           # s without a PeerState (12 missed messages at 25 Hz): that agent is lost
    'coordinator_timeout': 1.0,     # s without a plan heartbeat: coordinator lost
    'on_coordinator_loss': 'continue',   # continue | hold | land
    'coordinator_grace': 15.0,      # s of 'continue' before the swarm lands
    'on_peer_loss': 'land',         # land | hold | continue
    'hold_timeout': 20.0,           # s a latched HOLD lasts before the swarm lands
    'estimate_timeout': 0.25,       # s: own camera position older than this is lost
    'loss_grace': 0.0,              # s of hover on a late own position before the emergency landing.
                                    # 0 on hardware (at once); the simulation launch sets a few seconds,
                                    # so a stall of the rendering computer is not read as lost vision.
    'plan_accept_sec': 2.0,         # a FLY plan older than this is not started
    'takeoff_check_sec': 4.0,       # s after take-off by which every peer must be flying
    'touchdown_height': 0.20,
    'min_separation': 0.50,         # actual distance below this latches HOLD
    'prediction_separation': 0.56,  # predicted distance below this removes closing speed
    'prediction_sec': 0.65,
    'recovery_speed': 0.22,         # m/s away from a peer that is too close
    'column_margin': 0.30,          # m above a lost drone's last height kept clear
    'repulsion_gain': 0.05,         # m/s scale of the push-away term (paper eq. 9, repulsive part)
    'repulsion_range': 0.55,        # m, the push-away term is zero beyond this distance
                                    # (below the closest planned spacing, 0.59 m)
    'clock_lag_ok': 0.10,           # m: largest lag at which the plan clock runs at full speed
    'clock_lag_bad': 0.30,          # m: lag at which it runs at clock_min_rate
    'clock_min_rate': 0.5,
    'clock_gain': 1.0,              # 1/s, pull of each agent's clock towards the others' average
    'xy_limit': 1.26, 'z_limit': 3.048,
    'kp_xy': 1.2, 'kd_xy': 0.4, 'kp_z': 1.0, 'kd_z': 0.30,
    'max_xy_speed': 0.60, 'max_z_speed': 0.38, 'max_acceleration': 0.70,
}


def strictest(*intents):
    best = NONE
    for intent in intents:
        if RANK.get(intent, 0) > RANK[best]:
            best = intent
    return best


def validate_agent_parameters(p):
    if p['on_coordinator_loss'] not in ('continue', 'hold', 'land'):
        raise ValueError("on_coordinator_loss must be 'continue', 'hold' or 'land'")
    if p['on_peer_loss'] not in ('land', 'hold', 'continue'):
        raise ValueError("on_peer_loss must be 'land', 'hold' or 'continue'")
    if not 0.05 <= p['peer_timeout'] <= 2.0:
        raise ValueError('peer_timeout must be 0.05 to 2 s')
    if not 0.2 <= p['coordinator_timeout'] <= 5.0:
        raise ValueError('coordinator_timeout must be 0.2 to 5 s')
    if not 0.0 <= p['loss_grace'] <= 3.0:
        raise ValueError('loss_grace must be between 0 and 3 seconds')
    if not 0.0 <= p['coordinator_grace'] <= 120.0 or not 1.0 <= p['hold_timeout'] <= 120.0:
        raise ValueError('coordinator_grace must be 0 to 120 s and hold_timeout 1 to 120 s')
    if not 0.0 < p['min_separation'] <= p['prediction_separation']:
        raise ValueError('need 0 < min_separation <= prediction_separation')
    if not (0.1 <= p['clock_min_rate'] <= 1.0 and 0.0 < p['clock_lag_ok'] < p['clock_lag_bad']):
        raise ValueError('need 0.1 <= clock_min_rate <= 1 and 0 < clock_lag_ok < clock_lag_bad')
    if not 0.0 <= p['repulsion_gain'] <= 0.3 or not 0.0 < p['repulsion_range'] <= 1.5:
        raise ValueError('repulsion_gain must be 0 to 0.3 m/s and repulsion_range 0 to 1.5 m')


FORMATION_PHASES = ('line_formation', 'line_wave', 'to_circle', 'circle_wave', 'rotating_circle_wave',
                    'orbit', 'orbit_ramp', 'formation', 'wave', 'transition')


def clock_rate(lag, p):
    """Plan-clock speed for the largest lag in the swarm: 1 up to clock_lag_ok,
    falling linearly to clock_min_rate at clock_lag_bad."""
    if not math.isfinite(lag) or lag <= p['clock_lag_ok']:
        return 1.0
    u = min(1.0, (lag - p['clock_lag_ok']) / (p['clock_lag_bad'] - p['clock_lag_ok']))
    return 1.0 - u * (1.0 - p['clock_min_rate'])


def repulsion(d, gain, rng):
    """Repulsive part of the collision potential of the paper (eq. 9),
    U = 1/r^2 + log r^2 with r = d / rng: speed away from a neighbour,
    zero at d >= rng and growing without bound as d -> 0 (capped by the caller)."""
    if d >= rng or rng <= 0.0:
        return 0.0
    r = max(d / rng, 0.2)
    return gain * (2.0 / r ** 3 - 2.0 / r)


# --------------------------------------------------------------------------
# Plan
# --------------------------------------------------------------------------
def plan_reference(plan, t):
    """(positions, velocities, phase) of the whole swarm at node time t."""
    return reference_at(plan, t - plan['start_time'])


def reference_at(plan, elapsed):
    """(positions, velocities, phase) of the whole swarm at plan time `elapsed`."""
    command = plan['command']
    elapsed = max(0.0, elapsed)
    start = [tuple(p) for p in plan['start_positions']]
    if command == 'HOLD':
        return start, [(0., 0., 0.)] * len(start), 'hold'
    if command == 'LAND':
        return land_reference(elapsed, start, [tuple(v) for v in plan['start_velocities']])
    if command == 'FLY':
        shape = dict(altitude=plan['altitude'], spacing_scale=plan['spacing_scale'],
                     radius=plan['radius'], wave_amplitude=plan['wave_amplitude'],
                     wave_period=plan['wave_period'])
        if plan['kind'] == 'line_circle_wave':
            return line_circle_reference(elapsed, start, line_wave_sec=plan['line_wave_sec'], **shape)
        return staged_reference(plan['kind'], elapsed, start, **shape)
    raise ValueError(f'no reference for plan command {command!r}')


def check_plan(plan, ids):
    """'' if the plan can be flown by this swarm, else the reason."""
    if plan['command'] not in COMMANDS:
        return f"unknown plan command {plan['command']!r}"
    if plan['command'] == 'IDLE':
        return ''
    if list(plan['drone_ids']) != list(ids):
        return f"plan is for {list(plan['drone_ids'])}, this swarm is {list(ids)}"
    if len(plan['start_positions']) != len(ids) or len(plan['start_velocities']) != len(ids):
        return 'plan arrays do not match the drone list'
    values = [plan['start_time'], plan['altitude'], plan['radius'], plan['wave_amplitude'],
              plan['wave_period'], plan['line_wave_sec'], plan['spacing_scale']]
    values += [v for p in plan['start_positions'] for v in p] + [v for p in plan['start_velocities'] for v in p]
    if not all(math.isfinite(v) for v in values):
        return 'plan contains non-finite numbers'
    if plan['command'] == 'FLY' and plan['kind'] not in FLY_KINDS:
        return f"unknown mission kind {plan['kind']!r}"
    return ''


# --------------------------------------------------------------------------
# Peers
# --------------------------------------------------------------------------
class PeerTable:
    """Last PeerState of every other agent, timed by when it was RECEIVED
    (on this agent's clock), so clock offsets between computers do not matter."""

    def __init__(self, own_id, timeout):
        self.own_id, self.timeout = own_id, float(timeout)
        self.items = {}

    def update(self, item, t):
        if item['drone_id'] != self.own_id:
            self.items[item['drone_id']] = (dict(item), t)

    def get(self, drone_id):
        entry = self.items.get(drone_id)
        return entry[0] if entry else None

    def age(self, drone_id, t):
        entry = self.items.get(drone_id)
        return math.inf if entry is None else t - entry[1]

    def fresh(self, drone_id, t):
        return 0.0 <= self.age(drone_id, t) < self.timeout


def separation_velocity(own_p, v_cmd, obstacles, *, min_separation, prediction_separation,
                        prediction_sec, recovery_speed, column_margin, repulsion_gain=0.0,
                        repulsion_range=0.6):
    """Make this drone's own velocity safe against the other drones.

    obstacles: dicts with 'p', 'v' and 'column'. A live peer is a point moving
    with its shared velocity. A lost peer is a vertical column from the floor to
    above its last height (it is coming down under firmware control).
    Returns (velocity, closest distance, id of the closest obstacle).
    Reciprocal: both agents of a pair act, so each removes HALF of the closing
    speed of the pair (as in reciprocal velocity obstacles). A lost drone does
    not act, so the whole closing speed towards its column is removed.
    """
    v = list(v_cmd)
    closest, who = math.inf, None
    for ob in obstacles:
        q, qv = ob['p'], (0., 0., 0.) if ob['column'] else ob['v']
        if ob['column']:
            top = q[2] + column_margin
            if own_p[2] > top:
                rel = (own_p[0] - q[0], own_p[1] - q[1], own_p[2] - top)
            else:
                rel = (own_p[0] - q[0], own_p[1] - q[1], 0.0)
        else:
            rel = tuple(own_p[k] - q[k] for k in range(3))
        d = math.sqrt(sum(c * c for c in rel))
        if d < closest:
            closest, who = d, ob.get('id')
        n = tuple(c / d for c in rel) if d > 1e-6 else (1.0, 0.0, 0.0)
        if ob['column']:
            h = math.hypot(n[0], n[1])
            n = (n[0] / h, n[1] / h, 0.0) if h > 1e-6 else (1.0, 0.0, 0.0)
        rv = tuple(v[k] - qv[k] for k in range(3))
        rv2 = sum(c * c for c in rv)
        tca = 0.0 if rv2 < 1e-12 else max(0.0, min(prediction_sec, -sum(rel[k] * rv[k] for k in range(3)) / rv2))
        dmin = math.sqrt(sum((rel[k] + rv[k] * tca) ** 2 for k in range(3)))
        if dmin < prediction_separation:
            closing = -sum(rv[k] * n[k] for k in range(3))
            if closing > 0.0:
                share = 1.0 if ob['column'] else 0.5
                v = [v[k] + share * closing * n[k] for k in range(3)]
        if d < min_separation:
            v = [v[k] + recovery_speed * n[k] for k in range(3)]
        push = min(recovery_speed, repulsion(d, repulsion_gain, repulsion_range))
        if push > 0.0:
            v = [v[k] + push * n[k] for k in range(3)]
    return tuple(v), closest, who


# --------------------------------------------------------------------------
# One drone's decision making
# --------------------------------------------------------------------------
class AgentBrain:
    """Decides, every control tick, what one drone does.

    step() inputs:
      own      {'p','v','valid','age'} this drone's camera estimate
      backend  {'ready': bool, 'problem': str, 'landed': bool, 'emergency_done': bool}
               ready   : on the ground and fit to take off
               problem : non-empty when the link to the drone is bad
               landed  : the backend finished a controlled landing (back on the ground)
    It returns a dict with the action, the world-frame velocity and what this
    agent tells its peers (mode, intent, reason, phase, target).
    """

    def __init__(self, drone_id, ids, params=None):
        self.p = dict(AGENT_DEFAULTS, **(params or {}))
        validate_agent_parameters(self.p)
        self.id, self.ids = drone_id, tuple(ids)
        if drone_id not in self.ids:
            raise ValueError(f'{drone_id} is not one of {self.ids}')
        self.index = self.ids.index(drone_id)
        self.peers = PeerTable(drone_id, self.p['peer_timeout'])
        self.state = GROUND
        self.plan = None              # last plan heard from the coordinator
        self.plan_heard = None        # when (own clock)
        self.active = None            # plan being flown
        self.done_plan_id = 0         # last plan finished on the ground
        self.latched, self.latched_since, self.latch_reason = NONE, None, ''
        self.hold_point = None
        self.own_lost_since = None    # time this drone's own position became late (in the air)
        self.last_valid = {}          # peer id -> last position it reported as valid
        self.lost = {}                # peer id -> (last position, reason)
        self.coordinator_lost_at = None
        self.takeoff_at = None
        self.prev_v = (0., 0., 0.)
        self.emergency_reason = None
        self.reason = 'starting'
        self.phase = 'idle'
        self.closest = math.inf
        self.clock = 0.0              # plan time of the active plan (shared plan clock)
        self.rate = 1.0
        self.lag = 0.0
        self.events = []              # (t, text) for the logger and the tests

    # ---------------- inputs ----------------
    def on_plan(self, plan, t):
        problem = check_plan(plan, self.ids)
        if problem:
            self.note(t, 'plan rejected: ' + problem)
            return
        self.plan, self.plan_heard = plan, t

    def on_peer(self, item, t):
        self.peers.update(item, t)

    def note(self, t, text):
        if not self.events or self.events[-1][1] != text:
            self.events.append((t, text))

    # ---------------- helpers ----------------
    def coordinator_fresh(self, t):
        return self.plan_heard is not None and 0.0 <= t - self.plan_heard < self.p['coordinator_timeout']

    def latch(self, intent, reason, t):
        if RANK[intent] > RANK[self.latched]:
            self.latched, self.latched_since, self.latch_reason = intent, t, reason
            self.note(t, f'swarm intent {intent}: {reason}')

    def emergency(self, reason, t):
        if self.state != EMERGENCY:
            self.state, self.emergency_reason = EMERGENCY, reason
            self.note(t, 'EMERGENCY LANDING: ' + reason)

    def peers_ready_for(self, plan, t):
        waiting = []
        for d in self.ids:
            if d == self.id:
                continue
            item = self.peers.get(d)
            ok = (self.peers.fresh(d, t) and item is not None and
                  (item['mode'] == 'READY' or (item['mode'] in ('FLYING', 'HOLD') and item['plan_id'] == plan['plan_id'])))
            if not ok:
                waiting.append(d)
        return waiting

    def obstacles(self, t, columns_only=False):
        out = []
        for d in self.ids:
            if d == self.id:
                continue
            if d in self.lost:
                out.append({'id': d, 'p': self.lost[d][0], 'v': (0., 0., 0.), 'column': True})
                continue
            item = self.peers.get(d)
            if item is None or not self.peers.fresh(d, t):
                continue
            if item['mode'] not in ('FLYING', 'HOLD', 'LANDING', 'EMERGENCY'):
                continue
            if not item['position_valid']:
                # Its camera position is late (a peer hovering within loss_grace):
                # keep clear of the column above and below where it was last seen.
                if d in self.last_valid:
                    out.append({'id': d, 'p': self.last_valid[d], 'v': (0., 0., 0.), 'column': True})
                continue
            self.last_valid[d] = tuple(item['position'])
            age = min(0.2, max(0.0, self.peers.age(d, t)))     # extrapolate at most 0.2 s
            p = tuple(item['position'][k] + item['velocity'][k] * age for k in range(3))
            out.append({'id': d, 'p': p, 'v': tuple(item['velocity']), 'column': columns_only})
        return out

    def track(self, ref_p, ref_v, own, dt):
        g = self.p
        want = control_velocity_limited(ref_p, ref_v, own['p'], own['v'], g['kp_xy'], g['kd_xy'],
                                        g['kp_z'], g['kd_z'], g['max_xy_speed'], g['max_z_speed'])
        return slew_velocity(self.prev_v, want, g['max_acceleration'] * dt)

    def safe(self, v, own, t):
        g = self.p
        v, self.closest, who = separation_velocity(
            own['p'], v, self.obstacles(t), min_separation=g['min_separation'],
            prediction_separation=g['prediction_separation'], prediction_sec=g['prediction_sec'],
            recovery_speed=g['recovery_speed'], column_margin=g['column_margin'],
            repulsion_gain=g['repulsion_gain'], repulsion_range=g['repulsion_range'])
        xy = clamp_norm(v[:2], g['max_xy_speed'])
        return xy + (max(-g['max_z_speed'], min(g['max_z_speed'], v[2])),), who

    # ---------------- main step ----------------
    def step(self, t, dt, own, backend):
        g = self.p
        own_ok = bool(own and own['valid'] and own['age'] is not None and 0.0 <= own['age'] < g['estimate_timeout']
                      and all(math.isfinite(v) for v in tuple(own['p']) + tuple(own['v'])))
        out = {'action': A_IDLE, 'velocity': (0., 0., 0.), 'target': own['p'] if own_ok else (0., 0., 0.)}

        if self.state == GROUND:
            self.phase = 'idle'
            ready, why = True, 'ready'
            if not own_ok:
                ready, why = False, 'no fresh camera position'
            elif not in_arena(own['p'], xy=g['xy_limit'], zmin=-0.10, zmax=g['z_limit']):
                ready, why = False, 'outside the flight area'
            elif not backend['ready']:
                ready, why = False, backend['problem'] or 'drone not ready'
            self.reason = why
            plan = self.plan
            if (ready and plan is not None and plan['command'] == 'FLY' and plan['plan_id'] != self.done_plan_id
                    and self.coordinator_fresh(t) and 0.0 <= t - plan['start_time'] < g['plan_accept_sec']):
                waiting = self.peers_ready_for(plan, t)
                if waiting:
                    self.reason = 'plan received; waiting for ' + ', '.join(waiting)
                else:
                    self.active, self.state, self.takeoff_at = plan, AIR, t
                    self.clock, self.rate, self.lag = max(0.0, t - plan['start_time']), 1.0, 0.0
                    self.latched, self.latched_since, self.latch_reason = NONE, None, ''
                    self.lost.clear()
                    self.own_lost_since = None
                    self.coordinator_lost_at = None
                    self.prev_v = (0., 0., 0.)
                    self.note(t, f"take-off: plan {plan['plan_id']} ({plan['kind']})")
                    out['action'] = A_TAKEOFF
            mode = 'READY' if ready else 'NOT_READY'
            if self.state == AIR:
                mode = 'FLYING'
            return self.finish(out, mode, own_ok, t)

        if self.state == AIR:
            self.air_checks(t, own_ok, own, backend)

        if self.state == EMERGENCY:
            self.phase = 'emergency_landing'
            self.reason = self.emergency_reason
            out['action'] = A_EMERGENCY
            if own_ok:
                # Hold X/Y while the firmware lands, but move sideways away from
                # any drone above or below (everyone may be coming down).
                if self.hold_point is None:
                    self.hold_point = tuple(own['p'][:2])
                hold = control_velocity_limited(self.hold_point + (own['p'][2],), (0., 0., 0.), own['p'], own['v'],
                                                1.0, 0.0, 0.0, 0.0, 0.30, 0.0)
                v, self.closest, _ = separation_velocity(
                    own['p'], hold, self.obstacles(t, columns_only=True), min_separation=g['min_separation'],
                    prediction_separation=g['prediction_separation'], prediction_sec=g['prediction_sec'],
                    recovery_speed=g['recovery_speed'], column_margin=0.0)
                if math.hypot(v[0] - hold[0], v[1] - hold[1]) > 1e-6:
                    self.hold_point = tuple(own['p'][:2])
                out['velocity'] = (v[0], v[1], 0.0)
            return self.finish(out, 'EMERGENCY', own_ok, t)

        # ---- AIR, own position late but within loss_grace: hover until it is back
        if not own_ok:
            self.phase = 'hold'
            self.reason = ('own camera position late for %.2f s: hovering (lands after %.1f s)'
                           % (t - self.own_lost_since, g['loss_grace']))
            out.update(action=A_HOLD, velocity=(0., 0., 0.), target=self.hold_point or (0., 0., 0.))
            self.prev_v = (0., 0., 0.)
            return self.finish(out, 'HOLD', own_ok, t)

        # ---- AIR, following the plan or a latched HOLD
        if self.latched == HOLD:
            if self.hold_point is None:
                self.hold_point = tuple(own['p'])
            self.phase = 'hold'
            self.reason = 'swarm HOLD: ' + self.latch_reason
            v = self.track(self.hold_point, (0., 0., 0.), own, dt)
            v, _ = self.safe(v, own, t)
            out.update(action=A_HOLD, velocity=v, target=self.hold_point)
            self.prev_v = v
            return self.finish(out, 'HOLD', own_ok, t)

        self.hold_point = None
        self.advance_clock(t, dt)
        pos, vel, self.phase = reference_at(self.active, self.clock)
        ref_p, ref_v = pos[self.index], tuple(c * self.rate for c in vel[self.index])
        self.lag = (math.hypot(ref_p[0] - own['p'][0], ref_p[1] - own['p'][1])
                    if self.active['command'] == 'FLY' and self.phase in FORMATION_PHASES else 0.0)
        v = self.track(ref_p, ref_v, own, dt)
        v, _ = self.safe(v, own, t)
        self.prev_v = v
        out.update(velocity=v, target=ref_p)
        command = self.active['command']
        if command == 'LAND':
            if self.phase == 'landed' or own['p'][2] < g['touchdown_height']:
                out['action'] = A_TOUCHDOWN
                self.reason = 'touchdown'
                if backend.get('landed'):
                    self.state, self.done_plan_id = GROUND, self.active['plan_id']
                    self.active = None
                    self.note(t, 'landed')
                    return self.finish({'action': A_IDLE, 'velocity': (0., 0., 0.), 'target': own['p']},
                                       'READY', own_ok, t)
            else:
                out['action'] = A_FLY
                self.reason = 'controlled landing'
            return self.finish(out, 'LANDING', own_ok, t)
        out['action'] = A_FLY
        if command == 'HOLD':
            self.reason = 'coordinator HOLD'
            return self.finish(out, 'HOLD', own_ok, t)
        if not self.reason.startswith('coordinator lost'):
            self.reason = 'following plan %d' % self.active['plan_id']
        return self.finish(out, 'FLYING', own_ok, t)

    def air_checks(self, t, own_ok, own, backend):
        """Everything that can stop or change the flight, in order of severity."""
        g = self.p
        # A new HOLD or LAND plan from the coordinator replaces the one being
        # flown and clears a latched HOLD (never a LAND).
        plan = self.plan
        if (plan is not None and self.coordinator_fresh(t) and plan['command'] in ('HOLD', 'LAND')
                and plan['plan_id'] != self.active['plan_id']):
            self.active = plan
            self.note(t, f"coordinator plan {plan['plan_id']}: {plan['command']}")
            self.clock, self.rate = max(0.0, t - plan['start_time']), 1.0
            if self.latched == HOLD:
                self.latched, self.latched_since, self.latch_reason = NONE, None, ''
                self.hold_point = None
                self.prev_v = (0., 0., 0.)
        # 1. this drone itself
        if not own_ok:
            if self.own_lost_since is None or t < self.own_lost_since:
                self.own_lost_since = t
            if t - self.own_lost_since >= g['loss_grace']:
                return self.emergency('own camera position lost' + (
                    f" for {t - self.own_lost_since:.1f} s" if g['loss_grace'] > 0 else ''), t)
        else:
            self.own_lost_since = None
        if backend['problem']:
            return self.emergency('drone link: ' + backend['problem'], t)
        if backend.get('liftoff_failed'):
            return self.emergency('did not lift off', t)
        # 2. the other drones
        flying_plan = self.active['command'] == 'FLY'
        for d in self.ids:
            if d == self.id or d in self.lost:
                continue
            item = self.peers.get(d)
            why = None
            if not self.peers.fresh(d, t):
                why = f'no message for {self.peers.age(d, t):.2f} s'
            elif item['mode'] == 'EMERGENCY':
                why = 'emergency landing: ' + item['reason']
            elif (flying_plan and t - self.takeoff_at > g['takeoff_check_sec'] and
                  item['mode'] not in ('FLYING', 'HOLD', 'LANDING')):
                why = f"not flying ({item['mode']})"
            if why is not None:
                last = tuple(item['position']) if item is not None else None
                if last is None:
                    last = (0., 0., 0.)
                self.lost[d] = (last, why)
                self.note(t, f'peer {d} lost: {why}')
                if g['on_peer_loss'] == 'land':
                    self.latch(LAND, f'{d} lost ({why})', t)
                elif g['on_peer_loss'] == 'hold':
                    self.latch(HOLD, f'{d} lost ({why})', t)
        # 3. the coordinator
        if self.coordinator_fresh(t):
            if self.coordinator_lost_at is not None:
                self.note(t, 'coordinator back')
            self.coordinator_lost_at = None
        else:
            if self.coordinator_lost_at is None:
                self.coordinator_lost_at = t
                self.note(t, 'coordinator lost')
            lost_for = t - self.coordinator_lost_at
            policy = g['on_coordinator_loss']
            if self.active['command'] == 'FLY':
                if policy == 'land':
                    self.latch(LAND, 'coordinator lost', t)
                elif policy == 'hold':
                    self.latch(HOLD, 'coordinator lost', t)
                elif lost_for >= g['coordinator_grace']:
                    self.latch(LAND, f'coordinator lost for {lost_for:.0f} s', t)
                else:
                    self.reason = f"coordinator lost: flying plan {self.active['plan_id']} on its own " \
                                  f"({g['coordinator_grace'] - lost_for:.0f} s left)"
            elif self.active['command'] == 'HOLD' and lost_for >= g['hold_timeout']:
                self.latch(LAND, 'coordinator lost during HOLD', t)
        # 4. separation and flight area (actual, measured now; skipped while the own
        #    position is late within loss_grace, as there is no position to check)
        if own_ok and not in_arena(own['p'], xy=g['xy_limit'], zmin=-0.10, zmax=g['z_limit']):
            self.latch(HOLD, f'{self.id} outside the flight area', t)
        for ob in (self.obstacles(t) if own_ok else ()):
            if math.dist(own['p'], ob['p']) < g['min_separation'] and not ob['column']:
                self.latch(HOLD, f"{self.id} and {ob['id']} closer than {g['min_separation']:.2f} m", t)
        # 5. what the other agents ask for (only agents flying the same plan count)
        for d in self.ids:
            item = self.peers.get(d)
            if (d == self.id or item is None or not self.peers.fresh(d, t) or
                    item['plan_id'] != self.active['plan_id']):
                continue
            if item['intent'] in (HOLD, LAND):
                self.latch(item['intent'], f"asked by {d}: {item['reason']}", t)
        # 6. a HOLD does not last for ever
        if self.latched == HOLD and t - self.latched_since >= g['hold_timeout']:
            self.latch(LAND, f'HOLD lasted {g["hold_timeout"]:.0f} s', t)
        if self.latched == LAND:
            self.emergency('swarm LAND: ' + self.latch_reason, t)

    def advance_clock(self, t, dt):
        """Shared plan clock. HOLD and LAND plans run on real time; a FLY plan's
        clock runs at the rate set by the largest lag any agent reports, and is
        pulled towards the average of the other agents' clocks (consensus)."""
        g = self.p
        if self.active['command'] != 'FLY':
            self.clock, self.rate = max(0.0, t - self.active['start_time']), 1.0
            return
        lags, clocks = [self.lag], []
        for d in self.ids:
            item = self.peers.get(d)
            if (d == self.id or d in self.lost or item is None or not self.peers.fresh(d, t) or
                    item['plan_id'] != self.active['plan_id'] or item['mode'] not in ('FLYING',)):
                continue
            lags.append(float(item.get('lag', 0.0)))
            age = max(0.0, self.peers.age(d, t))
            clocks.append(float(item.get('plan_clock', self.clock)) + age * self.rate)
        self.rate = clock_rate(max(lags), g)
        pull = (sum(clocks) / len(clocks) - self.clock) if clocks else 0.0
        pull = max(-0.5, min(0.5, pull))           # a wrong peer cannot jump the clock
        self.clock += self.rate * dt + g['clock_gain'] * pull * dt

    def finish(self, out, mode, own_ok, t):
        out.update(mode=mode, intent=self.latched, reason=self.reason, phase=self.phase,
                   plan_id=self.active['plan_id'] if self.active else self.done_plan_id,
                   own_valid=own_ok, lag=self.lag if self.state == AIR else 0.0,
                   plan_clock=self.clock, rate=self.rate)
        return out
