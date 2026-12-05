"""ROS-independent continuous closest-approach safety logic, Gazebo only.

Positions and measured velocities come from the selected authoritative state
stream. Requested velocities are checked separately; targets are never used
as measurements. A simulation-truth source may be selected explicitly.
"""
import math
from .core import (IDS, norm, sub, add, scale, in_arena, minimum_separation, formation,
                   line_circle_duration, line_circle_reference, staged_reference)


# Lower bound for explicitly configured centre-to-centre separation limits [m].
MIN_SUPPORTED_SEPARATION = 0.35


# Camera heights of drones standing on the floor scatter a few cm either side of 0 ( tag size, floor fit ).
# The floor is the physical lower bound, so the arena check accepts the same 0.10 m as the bridge's ground check.
GROUND_TOLERANCE_M = -0.10


def _finite_vector(value):
    try:
        return len(value) == 3 and all(math.isfinite(x) for x in value)
    except (TypeError, ValueError):
        return False


def _finite_confidence(item):
    try:
        return math.isfinite(item.get('confidence', 1.))
    except (TypeError, ValueError):
        return False


def closest_approach(p, velocity, q, other_velocity, horizon):
    """Present distance, continuous minimum distance, and its time in seconds.

    The result assumes constant measured (or commanded) velocities; it is not
    a physical collision guarantee. Invalid/overflowing geometry is rejected.
    """
    if not all(_finite_vector(v) for v in (p, velocity, q, other_velocity)):
        raise ValueError('Expected finite 3D position and velocity vectors')
    if not math.isfinite(horizon) or horizon <= 0:
        raise ValueError('Prediction horizon must be positive and finite')
    relative = sub(p, q)
    relative_velocity = sub(velocity, other_velocity)
    if not _finite_vector(relative) or not _finite_vector(relative_velocity):
        raise ValueError('Relative geometry overflow')
    distance = math.hypot(*relative)
    speed = math.hypot(*relative_velocity)
    if not math.isfinite(distance) or not math.isfinite(speed):
        raise ValueError('Relative geometry overflow')
    if speed:
        # Unit velocity avoids squaring large/small values unnecessarily.
        projection = sum(r * (v / speed) for r, v in zip(relative, relative_velocity))
        time = min(horizon, max(0., -projection / speed))
    else:
        time = 0.
    closest = math.hypot(*(r + v*time for r, v in zip(relative, relative_velocity)))
    if not all(math.isfinite(x) for x in (distance, closest, time)):
        raise ValueError('Predicted geometry overflow')
    return distance, closest, time


def validate_collision_parameters(*, critical=.50, warning=.56, safe=.65,
                                  horizon=.65, timeout=.20):
    values = (critical, warning, safe, horizon, timeout)
    if not (all(math.isfinite(v) for v in values) and
            MIN_SUPPORTED_SEPARATION <= critical <= warning <= safe and horizon > 0 and 0 < timeout <= .20):
        raise ValueError('Invalid collision thresholds, horizon, or state timeout')


def collision_report(states, *, stamp, state_age, critical=.50, warning=.56,
                     safe=.65, horizon=.65, timeout=.20):
    """Six-pair diagnostic for the measured state, with fail-closed freshness.

    An untrustworthy state makes the global status UNKNOWN even when other
    pairs have usable metrics. Thresholds classify the closest predicted
    distance, which is never larger than the current distance.
    """
    validate_collision_parameters(critical=critical, warning=warning, safe=safe,
                                  horizon=horizon, timeout=timeout)
    time_valid = (math.isfinite(stamp) and math.isfinite(state_age) and
                  0 <= state_age <= timeout)
    states = states or {}
    valid = {}
    for drone in IDS:
        item = states.get(drone, {})
        valid[drone] = (time_valid and bool(item.get('valid', False)) and
                        _finite_vector(item.get('p')) and _finite_vector(item.get('v')) and
                        _finite_confidence(item))
    global_unknown = not time_valid or set(states) != set(IDS) or not all(valid.values())
    pairs = []
    order = {'SAFE': 0, 'ADVISORY': 1, 'WARNING': 2, 'CRITICAL': 3}
    status = 'SAFE'
    for i, a in enumerate(IDS):
        for b in IDS[i+1:]:
            pair = {'a': a, 'b': b, 'distance_m': None, 'predicted_distance_m': None,
                    'time_to_closest_s': None, 'level': 'UNKNOWN'}
            if valid[a] and valid[b]:
                try:
                    distance, predicted, closest_time = closest_approach(
                        states[a]['p'], states[a]['v'], states[b]['p'], states[b]['v'], horizon)
                except ValueError:
                    global_unknown = True
                else:
                    level = ('CRITICAL' if predicted <= critical else
                             'WARNING' if predicted <= warning else
                             'ADVISORY' if predicted < safe else 'SAFE')
                    pair.update(distance_m=distance, predicted_distance_m=predicted,
                                time_to_closest_s=closest_time, level=level)
                    if order[level] > order[status]:
                        status = level
            pairs.append(pair)
    return {'stamp': stamp if math.isfinite(stamp) else None,
            'status': 'UNKNOWN' if global_unknown else status, 'pairs': pairs}


def assess_reference_trajectory(kind, initial, *, altitude=1.10, spacing_scale=1.,
                                min_separation=.56, xy_limit=1.26, z_limit=3.048,
                                wave_amplitude=.10, radius=None, wave_period=10.0,
                                line_wave_sec=20.0):
    """Conservatively check every phase of the standard staged reference.

    Takeoff/formation use a shared monotone blend, so their exact minimum
    pair distance is the closest point on a relative line segment. Arena
    bounds are convex on those segments. The line's fixed X gaps and ring's
    rotation-invariant XY chords bound all future pair distances; amplitude
    and radius bound the future arena footprint for all time. This certifies
    the commanded reference geometry only, not tracking or physical safety.
    """
    if (len(initial) != len(IDS) or not all(_finite_vector(p) for p in initial) or
            not all(math.isfinite(v) for v in
                    (altitude, spacing_scale, min_separation, xy_limit, z_limit, wave_amplitude)) or
            not (MIN_SUPPORTED_SEPARATION <= min_separation and 0 < xy_limit <= 1.26 and
                 0 < z_limit <= 3.048 and 0 <= wave_amplitude < altitude - .10)):
        return False, 'invalid preflight geometry or limits'
    if kind not in ('line', 'circle', 'circle_rotating_wave', 'circle_orbit', 'line_circle_wave'):
        return False, 'invalid mission kind'
    if kind == 'line_circle_wave' or len(IDS) != 4:
        return verify_reference_numerically(
            kind, initial, altitude=altitude, spacing_scale=spacing_scale,
            min_separation=min_separation, xy_limit=xy_limit, z_limit=z_limit,
            wave_amplitude=wave_amplitude, radius=radius, wave_period=wave_period,
            line_wave_sec=line_wave_sec)
    try:
        goal = formation('line' if kind == 'line' else 'circle',
                         altitude=altitude, spacing_scale=spacing_scale,
                         radius_override=radius)
    except ValueError as exc:
        return False, str(exc)
    anchor = [(p[0], p[1], altitude) for p in initial]
    if not all(in_arena(p, xy=xy_limit, zmin=GROUND_TOLERANCE_M, zmax=z_limit)
               for p in list(initial) + anchor + goal):
        return False, 'trajectory endpoint outside arena'
    for label, start, end in (('takeoff', initial, anchor), ('formation', anchor, goal)):
        delta = [sub(q, p) for p, q in zip(start, end)]
        for i, a in enumerate(IDS):
            for j in range(i+1, len(IDS)):
                try:
                    _, closest, _ = closest_approach(start[i], delta[i], start[j], delta[j], 1.)
                except ValueError:
                    return False, f'{label} geometry invalid for {a} and {IDS[j]}'
                if closest < min_separation:
                    return False, f'{label} separation too small for {a} and {IDS[j]}'
    if kind == 'line':
        if wave_amplitude > xy_limit:
            return False, 'line wave outside arena'
        pair_bound = lambda p, q: abs(p[0] - q[0])
    else:
        if any(math.hypot(p[0], p[1]) > xy_limit for p in goal):
            return False, 'orbit outside arena'
        if kind != 'circle_orbit' and (altitude-wave_amplitude < 0 or altitude+wave_amplitude > z_limit):
            return False, 'circle wave outside arena'
        pair_bound = lambda p, q: math.dist(p[:2], q[:2])
    for i, a in enumerate(IDS):
        for j in range(i+1, len(IDS)):
            if pair_bound(goal[i], goal[j]) < min_separation:
                return False, f'wave/orbit separation too small for {a} and {IDS[j]}'
    return True, 'reference geometry accepted'


def verify_reference_numerically(kind, initial, *, altitude, spacing_scale, min_separation,
                                 xy_limit, z_limit, wave_amplitude, radius, wave_period,
                                 line_wave_sec, dt=0.05):
    """Sample the whole commanded reference and check every pair and the arena.

    Covers takeoff, every transition and one full ring revolution plus a wave
    period, which repeats afterwards. Certifies the commanded geometry only.
    """
    try:
        if kind == 'line_circle_wave':
            ref = lambda t: line_circle_reference(
                t, initial, altitude=altitude, spacing_scale=spacing_scale, radius=radius,
                wave_amplitude=wave_amplitude, wave_period=wave_period, line_wave_sec=line_wave_sec)
            end = line_circle_duration(line_wave_sec, wave_period=wave_period)
        else:
            ref = lambda t: staged_reference(
                kind, t, initial, altitude=altitude, spacing_scale=spacing_scale, radius=radius,
                wave_amplitude=wave_amplitude, wave_period=wave_period)
            end = 6.0 + 3.0 + 6.0 + 4.0 + 2*math.pi/0.20 + wave_period
        steps = int(end/dt) + 1
        for k in range(steps):
            pos, _, phase = ref(k*dt)
            for i in range(len(pos)):
                p = pos[i]
                if abs(p[0]) > xy_limit or abs(p[1]) > xy_limit or not GROUND_TOLERANCE_M <= p[2] <= z_limit:
                    return False, f'{IDS[i]} would leave the flight arena during {phase}'
                for j in range(i+1, len(pos)):
                    if math.dist(p, pos[j]) < min_separation:
                        return False, (f'{IDS[i]} and {IDS[j]} would come within '
                                       f'{math.dist(p, pos[j]):.2f} m during {phase}')
    except ValueError as exc:
        return False, str(exc)
    return True, 'reference geometry accepted'


def minimum_segment_distance(p0,p1,q0,q1):
    """Minimum pair separation during simultaneous linear movement."""
    return closest_approach(p0, sub(p1,p0), q0, sub(q1,q0), 1.)[1]


def closest_pair(states):
    """( distance, a, b ) of the closest pair of drones, centre to centre, or None for fewer than two."""
    best=None
    ids=[d for d in IDS if d in states]
    for i,a in enumerate(ids):
        for b in ids[i+1:]:
            dist=math.dist(states[a]['p'],states[b]['p'])
            if best is None or dist<best[0]:best=(dist,a,b)
    return best


def diverge_commands(states,speed,zone):
    """Horizontal velocities that move every drone away from its nearest neighbour.

    A drone whose nearest neighbour is farther than `zone` holds still ( zero ). Two drones at the same
    XY point split along X, so the pair never gets an identical command.
    """
    out={d:(0.,0.,0.) for d in IDS}
    for i,a in enumerate(IDS):
        others=[b for b in IDS if b!=a and b in states]
        if a not in states or not others:continue
        b=min(others,key=lambda o:math.dist(states[a]['p'],states[o]['p']))
        if math.dist(states[a]['p'],states[b]['p'])>zone:continue
        dx=states[a]['p'][0]-states[b]['p'][0];dy=states[a]['p'][1]-states[b]['p'][1]
        length=math.hypot(dx,dy)
        if length<1e-3:dx,dy,length=(1. if IDS.index(a)<IDS.index(b) else -1.),0.,1.
        out[a]=(speed*dx/length,speed*dy/length,0.)
    return out


def evaluate_safety(states,requested,targets,*,min_sep=0.50,
                    prediction_separation=0.56,
                    prediction_sec=0.65,zmax=3.048,xymax=1.26,
                    recovery_speed=0.22,predict_collisions=True,predict_vertical=True):
    """Return mode, reason, commands, current min distance, tracking rmse.

    If any altitude exceeds the geofence, use a *bounded down-command* for
    affected aircraft only when all measurements are valid and pairwise XY
    separation is sufficient. No motor cutoff. This is not certified safety.

    predict_vertical=False ( hardware ): the look-ahead checks only the XY boundary. A predicted height
    above zmax is not a reason to hold: the measured height above zmax already gets the bounded descent
    above, and one noisy camera height ( 4 Dec: +10 cm in one frame, 0.41 m/s ) made a 0.65 s look-ahead
    cross z_limit and landed a hovering swarm.
    """
    zero={d:(0.,0.,0.) for d in IDS}
    if set(states)!=set(IDS) or set(requested)!=set(IDS) or set(targets)!=set(IDS):
        return 'HOLD','missing drone IDs',zero,-1.,-1.
    if not all(states[d]['valid'] and _finite_confidence(states[d]) for d in IDS):
        return 'HOLD','stale or invalid localization',zero,-1.,-1.
    if not (MIN_SUPPORTED_SEPARATION <= min_sep <= prediction_separation and prediction_sec > 0
            and 0 < recovery_speed <= .40 and 0 < xymax <= 1.26 and 0 < zmax <= 3.048):
        raise ValueError('Unsafe separation, prediction, recovery, or arena limits')
    if not all(all(math.isfinite(a) for values in
               (states[d]['p'],states[d]['v'],requested[d],targets[d]['p'])
               for a in values) for d in IDS):
        return 'HOLD','nonfinite state, reference or command',zero,-1.,-1.
    points=[states[d]['p'] for d in IDS]
    distance=minimum_separation(points)
    error=math.sqrt(sum(norm(sub(states[d]['p'],targets[d]['p']))**2 for d in IDS)/len(IDS))
    # predict_collisions=False ( hardware ): no separation checks here at all, neither the present
    # distance nor the predicted paths. The safety node lands the swarm on a measured gap instead.
    if predict_collisions and distance<min_sep:
        for i,a in enumerate(IDS):
            for j in range(i+1,len(IDS)):
                if math.dist(points[i],points[j])<min_sep:
                    return 'HOLD',f'actual separation violation: {a} and {IDS[j]}',zero,distance,error
    def unsafe_pair(velocities):
        for i,a in enumerate(IDS):
            for j in range(i+1,len(IDS)):
                b=IDS[j]
                try:
                    present,closest,_=closest_approach(points[i],velocities[a],points[j],velocities[b],prediction_sec)
                except ValueError:
                    return a,b
                if closest < min_sep or (closest < prediction_separation and closest < present-1e-8):
                    return a,b
        return None
    if any(abs(p[0])>xymax or abs(p[1])>xymax for p in points):
        return 'HOLD','horizontal boundary violation',zero,distance,error
    outside=[d for d in IDS if states[d]['p'][2]>zmax]
    if outside:
        # Receding directly downward is allowed only if horizontal positions
        # are adequately separated. This avoids closing the XY gap during descent.
        for i,a in enumerate(IDS):
            for b in IDS[i+1:]:
                if math.dist(states[a]['p'][:2],states[b]['p'][:2])<prediction_separation:
                    return 'HOLD',f'recovery blocked by XY separation: {a} and {b}',zero,distance,error
        recover={d:(0.,0.,-recovery_speed) if d in outside else (0.,0.,0.) for d in IDS}
        for name,velocities in (('measured',{d:states[d]['v'] for d in IDS}),('recovery',recover)):
            pair=unsafe_pair(velocities) if predict_collisions else None
            if pair:
                return 'HOLD',f'predicted path separation violation ({name}): {pair[0]} and {pair[1]}',zero,distance,error
        return 'RECOVERY_DESCEND','high altitude: bounded descent; no disarm',recover,distance,error
    if any(not in_arena(p,xy=xymax,zmin=GROUND_TOLERANCE_M,zmax=zmax) for p in points):
        return 'HOLD','arena boundary violation',zero,distance,error
    # Check both the requested response and current measured inertia. Linear
    # endpoints alone miss collisions that occur inside the prediction horizon.
    # Thresholds are absolute centre-to-centre distances. The prediction
    # threshold is not an additional buffer on top of min_sep.
    for name,velocities in (('requested',requested),('measured',{d:states[d]['v'] for d in IDS})):
        future=[add(states[d]['p'],scale(velocities[d],prediction_sec)) for d in IDS]
        pair=unsafe_pair(velocities) if predict_collisions else None
        if pair:
            return 'HOLD',f'predicted path separation violation ({name}): {pair[0]} and {pair[1]}',zero,distance,error
        if not all(in_arena(p,xy=xymax,zmin=GROUND_TOLERANCE_M,zmax=zmax) if predict_vertical
                   else abs(p[0])<=xymax and abs(p[1])<=xymax for p in future):
            return 'HOLD','predicted boundary violation',zero,distance,error
    reason='separation warning: nonclosing motion' if predict_collisions and distance<prediction_separation else 'nominal'
    return 'FLIGHT',reason,requested,distance,error
