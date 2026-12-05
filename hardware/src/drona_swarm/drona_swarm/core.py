"""ROS-independent formation, dynamics and control mathematics.

Coordinates: right-handed ENU-style world, metres and seconds. Drone IDs
are d1..dN (default N=4); vision messages carry explicit stable IDs.
"""
import math
import os

MIN_DRONES, MAX_DRONES = 2, 10
N_DRONES = int(os.environ.get('DRONA_NUM_DRONES', '4'))
if not MIN_DRONES <= N_DRONES <= MAX_DRONES:
    raise ValueError(f'DRONA_NUM_DRONES must be between {MIN_DRONES} and {MAX_DRONES}')
IDS = tuple(f'd{i+1}' for i in range(N_DRONES))
# mission.mirror_x ( hardware launch sets DRONA_MIRROR_X=1 ): every formation slot x -> -x, so the line
# runs d1 at +X ... dN at -X and the four-drone ring is mirrored the same way. Used when the drones
# are laid out in reverse order on the floor; separations and the arena fit are unchanged.
MIRROR_X = os.environ.get('DRONA_MIRROR_X', '0') == '1'


def _mirror(points):
    return [(-p[0], p[1], p[2]) for p in points] if MIRROR_X else list(points)

# Live-tunable mission geometry (variable swarm size).
RING_SEPARATION = 0.60      # minimum neighbour chord accepted for a ring, m
RING_COMFORT = 0.66         # neighbour chord used for the default ring, m
MAX_RING_RADIUS = 1.20      # keeps the ring inside the 1.26 m flight square
MAX_WAVE_AMPLITUDE = 0.50   # m; peak wave speed stays under the 0.38 m/s Z limit
LINE_HALF_SPAN = 1.20       # half-width available to a line formation, m


def ring_angles(n):
    """Angle of drone i on the ring for swarms other than the four-drone layout.

    d1 is at the top and the order runs clockwise. The same angles are used for
    the generated spawn ring, so the formation transition never crosses paths.
    """
    return [math.pi/2 - 2*math.pi*i/n for i in range(n)]


def min_ring_radius(n, separation=RING_SEPARATION):
    return separation / (2*math.sin(math.pi/n)) if n > 1 else 0.0


def default_ring_radius(n, spacing_scale=1.0):
    """0.95 m (scaled) for small swarms, larger rings when neighbours would crowd."""
    need = RING_COMFORT / (2*math.sin(math.pi/n)) if n > 1 else 0.0
    r = max(0.95*spacing_scale, math.ceil(need*20)/20)
    return min(r, MAX_RING_RADIUS)


def line_gap(n, spacing=0.8, spacing_scale=1.0):
    gap = spacing*spacing_scale
    if n > 1:
        gap = min(gap, 2*LINE_HALF_SPAN/(n-1))
    return gap


LINE_ROW_GAP = 0.90         # distance between the two rows of a long line, m


def line_shape(n, spacing=0.8, spacing_scale=1.0):
    """(columns, rows, column gap) of the line formation.

    Up to five drones fly one straight line. Six or more cannot fit one
    line inside the 2.52 m flight square with 0.56 m gaps, so they fly two
    parallel lines 0.90 m apart whose columns are aligned.
    """
    if n == 4:
        return 4, 1, spacing*spacing_scale
    if n <= 5:
        return n, 1, line_gap(n, spacing, spacing_scale)
    cols = math.ceil(n/2)
    return cols, 2, min(spacing*spacing_scale, 2*LINE_HALF_SPAN/(cols-1))


def line_column(i, n, spacing_scale=1.0):
    """Column index of drone i and the number of columns (wave phase source)."""
    cols, _, _ = line_shape(n, spacing_scale=spacing_scale)
    return (i if i < cols else i - cols), cols


def line_layout(n, spacing=0.8, spacing_scale=1.0, altitude=0.0):
    """Line slots in drone order: front row left to right, then the back row."""
    cols, rows, gap = line_shape(n, spacing, spacing_scale)
    out = []
    for i in range(n):
        c, _ = line_column(i, n, spacing_scale)
        y = 0.0 if rows == 1 else (LINE_ROW_GAP/2 if i < cols else -LINE_ROW_GAP/2)
        out.append(((c - (cols-1)/2)*gap, y, altitude))
    return _mirror(out)


def spawn_positions(n, z=0.023, radius=None):
    """Ground start poses used by the generated world: the line layout."""
    if n == 4 and radius is None:
        return [(x, 0.0, z) for x in (-1.2, -0.4, 0.4, 1.2)]
    return line_layout(n, altitude=z)


def _segment_min_distance(a0, a1, b0, b1):
    """Smallest distance between two points moving together along straight segments."""
    d0 = [x - y for x, y in zip(a0, b0)]
    dd = [(x1 - x0) - (y1 - y0) for x0, x1, y0, y1 in zip(a0, a1, b0, b1)]
    den = sum(v*v for v in dd)
    t = 0.0 if den < 1e-12 else max(0.0, min(1.0, -sum(p*q for p, q in zip(d0, dd))/den))
    return math.sqrt(sum((p + t*q)**2 for p, q in zip(d0, dd)))


_RING_PLANS = {}


def ring_plan(start_xy, n):
    """Ring angle and ring slot for every drone, planned from its start position.

    Concurrent assignment (minimum total squared distance, as in CAPT) over a
    sweep of ring rotations; the rotation whose straight synchronized paths keep
    the largest clearance wins. Planned at the nominal radius so a later radius
    change only scales the ring and never reassigns drones.
    """
    key = (n,) + tuple(round(v, 3) for p in start_xy for v in p[:2])
    if key in _RING_PLANS:
        return _RING_PLANS[key]
    from scipy.optimize import linear_sum_assignment
    r = default_ring_radius(n)
    best = None
    for step in range(48):
        offset = 2*math.pi/n*step/48
        angles = [offset + 2*math.pi*k/n for k in range(n)]
        goals = [(r*math.cos(a), r*math.sin(a)) for a in angles]
        cost = [[(p[0]-g[0])**2 + (p[1]-g[1])**2 for g in goals] for p in start_xy]
        rows, cols = linear_sum_assignment(cost)
        slot = [0]*n
        for i, k in zip(rows, cols):
            slot[i] = int(k)
        ends = [goals[slot[i]] for i in range(n)]
        clearance = min((_segment_min_distance(start_xy[i][:2], ends[i], start_xy[j][:2], ends[j])
                         for i in range(n) for j in range(i+1, n)), default=9.0)
        total = sum(cost[i][slot[i]] for i in range(n))
        score = (round(clearance, 4), -total)
        if best is None or score > best[0]:
            best = (score, [angles[slot[i]] for i in range(n)], slot)
    _RING_PLANS[key] = (best[1], best[2])
    return _RING_PLANS[key]


def circle_goal(start_xy, n, altitude, radius):
    """(ring positions, wave slot per drone) reached from the given start positions."""
    if n == 4:
        goal = formation('circle', altitude=altitude, radius_override=radius)
        return goal, list(range(n))
    angles, slot = ring_plan(start_xy, n)
    return [(radius*math.cos(a), radius*math.sin(a), altitude) for a in angles], slot


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def scale(a, s):
    return tuple(x * s for x in a)


def norm(a):
    return math.sqrt(sum(x * x for x in a))


def clamp_norm(a, maximum):
    length = norm(a)
    return scale(a, min(1.0, maximum / length)) if length > 1e-12 else tuple(a)


def minimum_separation(positions):
    ps = list(positions)
    return min((norm(sub(ps[i], ps[j])) for i in range(len(ps))
                for j in range(i + 1, len(ps))), default=float('inf'))


def formation(kind, spacing=0.8, radius=0.95, altitude=1.10, *, spacing_scale=1.0,
              radius_override=None):
    """Equal X anchors or equal-angle ring inside the 3 m flight square.

    A scale of .8 reduces the line gap and ring radius by exactly 20%.
    Unsupported layouts fail explicitly rather than changing their spacing.
    """
    if (not all(math.isfinite(v) for v in (spacing,radius,altitude,spacing_scale))
            or not .8 <= spacing_scale <= 1.0):
        raise ValueError('spacing_scale must be between 0.8 and 1.0')
    n = len(IDS)
    if kind == 'line':
        if n == 4:
            gap = spacing * spacing_scale
            if gap < .50 or gap * (n-1) / 2 > 1.26:
                raise ValueError('Line does not fit the physical flight envelope')
            return _mirror([((i - (n-1)/2) * gap, 0.0, altitude) for i in range(n)])
        cols, rows, gap = line_shape(n, spacing, spacing_scale)
        if gap < .56 or gap*(cols-1)/2 > 1.26:
            raise ValueError(f'A line of {n} drones does not fit the flight envelope')
        return line_layout(n, spacing, spacing_scale, altitude)
    if kind == 'circle':
        safe_radius = radius * spacing_scale if radius_override is None else float(radius_override)
        if safe_radius > 1.26 or 2*safe_radius*math.sin(math.pi/n) < .50:
            raise ValueError('Circle does not fit the physical flight envelope')
        if n == 4:
            # Four-drone order keeps formation transitions non-crossing.
            angles = [3*math.pi/4, 5*math.pi/4,
                      7*math.pi/4, math.pi/4]
            return _mirror([(safe_radius*math.cos(a), safe_radius*math.sin(a), altitude)
                            for a in angles])
        # Same angular order as the generated spawn ring.
        return _mirror([(safe_radius*math.cos(a), safe_radius*math.sin(a), altitude)
                        for a in ring_angles(n)])
    raise ValueError('Unsupported formation: ' + str(kind))


def min_jerk(t, duration):
    """Return blend fraction and time derivative; both zero outside segment."""
    if t <= 0.0:
        return 0.0, 0.0
    if t >= duration:
        return 1.0, 0.0
    u = t / duration
    return (10*u**3 - 15*u**4 + 6*u**5,
            (30*u**2 - 60*u**3 + 30*u**4) / duration)


def reference(kind, elapsed, initial, transition=6.0, amplitude=0.14,
              period=7.0, spacing=0.8, radius=0.95, spacing_scale=1.0):
    """Return (target_position, target_velocity) for all four drones."""
    if len(initial) != len(IDS):
        raise ValueError('One initial position per drone required')
    targets = formation(kind, spacing, radius, spacing_scale=spacing_scale)
    b, bdot = min_jerk(elapsed, transition)
    pos, vel = [], []
    for i in range(len(IDS)):
        delta = sub(targets[i], initial[i])
        p = add(initial[i], scale(delta, b))
        v = scale(delta, bdot)
        # The line wave travels along Y. The circle rotates in XY while its
        # phase-shifted wave travels along Z, as in the staged mission.
        if elapsed > transition:
            wtime = elapsed - transition
            if kind=='circle':
                theta,theta_dot=orbit_angle(wtime)
                c,s=math.cos(theta),math.sin(theta)
                x,y=p[:2]
                p=(c*x-s*y,s*x+c*y,p[2])
                v=(-theta_dot*p[1],theta_dot*p[0],v[2])
            phase = 2*math.pi*wtime/period - i*2*math.pi/len(IDS)
            wave = amplitude * math.sin(phase)
            # Ramp the wave in smoothly over 2 seconds, including its derivative.
            ramp, rampdot = min_jerk(wtime, 2.0)
            axis=1 if kind=='line' else 2
            p=list(p);v=list(v)
            p[axis]+=ramp*wave
            v[axis]+=rampdot*wave+ramp*amplitude*(2*math.pi/period)*math.cos(phase)
            p=tuple(p);v=tuple(v)
        pos.append(p)
        vel.append(v)
    return pos, vel


def orbit_angle(elapsed, omega=0.20, ramp_duration=4.0):
    """Integrated minimum-jerk angular speed: angle and angular velocity.

    Unlike omega*t, both the angular speed and acceleration begin at zero.
    """
    if elapsed <= 0.0:
        return 0.0, 0.0
    if elapsed < ramp_duration:
        u = elapsed / ramp_duration
        blend = 10*u**3 - 15*u**4 + 6*u**5
        integral = ramp_duration*(2.5*u**4 - 3*u**5 + u**6)
        return omega*integral, omega*blend
    return omega*(elapsed - 0.5*ramp_duration), omega


def staged_reference(kind, elapsed, initial, *, altitude=1.10,
                     takeoff_sec=6.0, settle_sec=3.0, transition_sec=6.0,
                     omega=0.20, orbit_ramp_sec=4.0,
                     wave_amplitude=0.10, wave_period=10.0,
                     wave_ramp_sec=3.0, spacing_scale=1.0, radius=None):
    """Mission reference including takeoff, settle, formation, orbit, wave.

    Modes: line (MoM Task 1: X anchors with a travelling Y wave),
    circle (MoM Task 2: rotating XY ring with a simultaneous Z wave),
    circle_rotating_wave (backward-compatible alias for Task 2),
    circle_orbit (optional rotating ring only).
    The timestamp is shared by all four drones.
    Returns (positions, velocities, named_phase). Coordinates are ENU.
    """
    if len(initial) != len(IDS):
        raise ValueError('Expected one starting pose per drone')
    if kind not in ('line', 'circle', 'circle_rotating_wave', 'circle_orbit'):
        raise ValueError('Unknown mission kind')
    if not (0.0 <= wave_amplitude < altitude - 0.10 and
            wave_period > 0 and 0.0 < omega < 1.0):
        raise ValueError('Invalid wave or angular parameters')
    t = max(0.0, elapsed)
    p0 = [(float(p[0]), float(p[1]), float(p[2])) for p in initial]
    if t < takeoff_sec:
        phase = 'takeoff'
        a, adot = min_jerk(t, takeoff_sec)
        positions=[(p[0],p[1],p[2]+a*(altitude-p[2])) for p in p0]
        velocities=[(0.,0.,adot*(altitude-p[2])) for p in p0]
        return positions, velocities, phase
    if t < takeoff_sec + settle_sec:
        return ([(p[0],p[1],altitude) for p in p0],
                [(0.,0.,0.) for _ in IDS], 'stabilize')
    ft = t - takeoff_sec - settle_sec
    n = len(IDS)
    if kind != 'line' and n != 4:
        # Larger swarms start in a line: plan a crossing-free ring assignment.
        goal, ring_slot = circle_goal([(p[0], p[1]) for p in p0], n, altitude,
                                      default_ring_radius(n, spacing_scale) if radius is None else radius)
    else:
        goal = formation('line' if kind=='line' else 'circle', altitude=altitude,
                         spacing_scale=spacing_scale, radius_override=radius)
        ring_slot = list(range(n))
    a, adot = min_jerk(ft, transition_sec)
    anchor = [(p[0],p[1],altitude) for p in p0]
    if ft < transition_sec:
        pos=[add(anchor[i],scale(sub(goal[i],anchor[i]),a)) for i in range(len(IDS))]
        vel=[scale(sub(goal[i],anchor[i]),adot) for i in range(len(IDS))]
        if kind != 'line' and n != 4:
            # Same checkerboard vertical stagger as the line-to-ring mission.
            bump, bumpdot = math.sin(math.pi*a), math.pi*math.cos(math.pi*a)*adot
            for i in range(n):
                h = stagger_side(i, n, spacing_scale)*TRANSFER_STAGGER
                pos[i] = (pos[i][0], pos[i][1], pos[i][2] + h*bump)
                vel[i] = (vel[i][0], vel[i][1], vel[i][2] + h*bumpdot)
        return pos, vel, 'formation'
    ot=ft-transition_sec
    if kind == 'line':
        pos=list(goal)
        vel=[(0.,0.,0.) for _ in IDS]
        phase='line_wave'
    else:
        theta, theta_dot = orbit_angle(ot,omega,orbit_ramp_sec)
        pos=[];vel=[]
        for x,y,_ in goal:
            c,sin_t=math.cos(theta),math.sin(theta)
            rx=c*x-sin_t*y; ry=sin_t*x+c*y
            pos.append((rx,ry,altitude))
            vel.append((-theta_dot*ry,theta_dot*rx,0.))
        if kind=='circle_orbit':
            return pos,vel,'orbit' if ot>=orbit_ramp_sec else 'orbit_ramp'
        phase='circle_wave' if kind=='circle' else 'rotating_circle_wave'
    # Orbit and wave ramp together, preserving position/velocity continuity.
    active=ot
    if active>0.0:
        ramp,rampdot=min_jerk(active,wave_ramp_sec)
        for i in range(len(IDS)):
            if n == 4:
                index, count = i, n
            elif kind == 'line':
                index, count = line_column(i, n, spacing_scale)
            else:
                index, count = ring_slot[i], n
            phi=2*math.pi*active/wave_period-index*2*math.pi/count
            wav=wave_amplitude*math.sin(phi)
            vwav=wave_amplitude*(2*math.pi/wave_period)*math.cos(phi)
            axis=1 if kind=='line' else 2
            p=list(pos[i]);v=list(vel[i])
            p[axis]+=ramp*wav
            v[axis]+=rampdot*wav+ramp*vwav
            pos[i]=tuple(p);vel[i]=tuple(v)
    return pos,vel,phase


def stagger_side(i, n, spacing_scale=1.0):
    """+1/-1 checkerboard over the line layout: neighbours always move apart in z."""
    cols, _, _ = line_shape(n, spacing_scale=spacing_scale)
    col, _ = line_column(i, n, spacing_scale)
    return 1 if (col + (0 if i < cols else 1)) % 2 == 0 else -1


# m, vertical offset at the middle of the line-to-ring move. DRONA_TRANSFER_STAGGER
# ( from mission.transfer_stagger_m via the launch file ) may lower it, e.g. for two drones
# flying low under a short camera; 0 disables it.
TRANSFER_STAGGER = float(os.environ.get('DRONA_TRANSFER_STAGGER', '0.25'))
if not 0.0 <= TRANSFER_STAGGER <= 0.25:
    raise ValueError('DRONA_TRANSFER_STAGGER must be between 0 and 0.25 m')
LINE_CIRCLE_TIMES = {'takeoff': 6.0, 'stabilize': 3.0, 'line_formation': 6.0,
                     'to_circle': 8.0, 'wave_ramp': 3.0, 'orbit_ramp': 4.0}


def line_circle_reference(elapsed, initial, *, altitude=1.10, spacing_scale=1.0,
                          radius=None, wave_amplitude=0.10, wave_period=10.0,
                          line_wave_sec=20.0, omega=0.20):
    """Line, then line wave, then ring, then rotating ring with a Z wave.

    1 takeoff straight up from the ground line      ('takeoff')
    2 hover                                          ('stabilize')
    3 settle into the exact line slots               ('line_formation')
    4 travelling Y wave along the line, faded in and out so it ends at rest
                                                     ('line_wave')
    5 move to crossing-free ring slots               ('to_circle')
    6 rotate the ring with a travelling Z wave       ('circle_wave')
    All drones share one timeline. Returns (positions, velocities, phase).
    """
    n = len(IDS)
    T = LINE_CIRCLE_TIMES
    if not (0.0 <= wave_amplitude < altitude - 0.10 and wave_period > 0
            and line_wave_sec >= 2*T['wave_ramp'] and 0.0 < omega < 1.0):
        raise ValueError('Invalid wave, line-wave duration or angular parameters')
    r = default_ring_radius(n, spacing_scale) if radius is None else radius
    t = max(0.0, elapsed)
    p0 = [(float(p[0]), float(p[1]), float(p[2])) for p in initial]
    line = line_layout(n, spacing_scale=spacing_scale, altitude=altitude)
    zero = [(0., 0., 0.)]*n
    if t < T['takeoff']:
        a, adot = min_jerk(t, T['takeoff'])
        return ([(p[0], p[1], p[2] + a*(altitude - p[2])) for p in p0],
                [(0., 0., adot*(altitude - p[2])) for p in p0], 'takeoff')
    t -= T['takeoff']
    anchor = [(p[0], p[1], altitude) for p in p0]
    if t < T['stabilize']:
        return anchor, zero, 'stabilize'
    t -= T['stabilize']
    if t < T['line_formation']:
        a, adot = min_jerk(t, T['line_formation'])
        return ([add(anchor[i], scale(sub(line[i], anchor[i]), a)) for i in range(n)],
                [scale(sub(line[i], anchor[i]), adot) for i in range(n)], 'line_formation')
    t -= T['line_formation']
    if t < line_wave_sec:
        up, updot = min_jerk(t, T['wave_ramp'])
        down, downdot = min_jerk(t - (line_wave_sec - T['wave_ramp']), T['wave_ramp'])
        env, envdot = up - down, updot - downdot
        pos, vel = [], []
        for i in range(n):
            c, cols = line_column(i, n, spacing_scale)
            phi = 2*math.pi*t/wave_period - c*2*math.pi/cols
            w = wave_amplitude*math.sin(phi)
            wdot = wave_amplitude*(2*math.pi/wave_period)*math.cos(phi)
            pos.append((line[i][0], line[i][1] + env*w, altitude))
            vel.append((0., envdot*w + env*wdot, 0.))
        return pos, vel, 'line_wave'
    t -= line_wave_sec
    ring, slot = circle_goal([(p[0], p[1]) for p in line], n, altitude, r)
    if t < T['to_circle']:
        a, adot = min_jerk(t, T['to_circle'])
        # Vertical stagger: alternate drones (rows, or every other drone of a
        # single line) rise or dip by TRANSFER_STAGGER mid-move, adding clearance
        # where paths pass close. Zero at both ends, smooth in position and speed.
        bump, bumpdot = math.sin(math.pi*a), math.pi*math.cos(math.pi*a)*adot
        pos, vel = [], []
        for i in range(n):
            h = stagger_side(i, n, spacing_scale)*TRANSFER_STAGGER
            p = add(line[i], scale(sub(ring[i], line[i]), a))
            v = scale(sub(ring[i], line[i]), adot)
            pos.append((p[0], p[1], p[2] + h*bump))
            vel.append((v[0], v[1], v[2] + h*bumpdot))
        return pos, vel, 'to_circle'
    t -= T['to_circle']
    theta, theta_dot = orbit_angle(t, omega, T['orbit_ramp'])
    c, s_ = math.cos(theta), math.sin(theta)
    ramp, rampdot = min_jerk(t, T['wave_ramp'])
    pos, vel = [], []
    for i, (x, y, _) in enumerate(ring):
        rx, ry = c*x - s_*y, s_*x + c*y
        phi = 2*math.pi*t/wave_period - slot[i]*2*math.pi/n
        w = wave_amplitude*math.sin(phi)
        wdot = wave_amplitude*(2*math.pi/wave_period)*math.cos(phi)
        pos.append((rx, ry, altitude + ramp*w))
        vel.append((-theta_dot*ry, theta_dot*rx, rampdot*w + ramp*wdot))
    return pos, vel, 'circle_wave'


def line_circle_duration(line_wave_sec=20.0, omega=0.20, wave_period=10.0):
    """Time to the end of one full ring revolution (used by the preflight check)."""
    T = LINE_CIRCLE_TIMES
    lead = T['takeoff'] + T['stabilize'] + T['line_formation'] + line_wave_sec + T['to_circle']
    return lead + T['orbit_ramp'] + 2*math.pi/omega + wave_period


def land_reference(elapsed, initial, initial_velocities=None, *,
                   duration=9.0, touchdown_z=0.045, brake_sec=2.0):
    """Controlled near-ground descent with C1 velocity continuity on entry.

    Horizontal speed is smoothly reduced to zero over brake_sec. Vertical
    velocity is blended with the descent trajectory. Does NOT disarm motors.
    """
    v0=initial_velocities or [(0.,0.,0.) for _ in initial]
    if len(initial)!=len(v0):
        raise ValueError('Initial positions and velocities must match')
    u=min(1.,max(0.,elapsed/brake_sec))
    # Integral of v(t)=v0*(1-3u²+2u³); smooth velocity and acceleration.
    integral=brake_sec*(u-u**3+0.5*u**4)
    derivative=1-3*u*u+2*u**3 if elapsed<brake_sec else 0.
    a,adot=min_jerk(max(0.,elapsed),duration)
    pos=[];vel=[]
    for p,v in zip(initial,v0):
        zdelta=touchdown_z-p[2]-0.5*brake_sec*v[2]
        pos.append((p[0]+integral*v[0],p[1]+integral*v[1],
                    p[2]+integral*v[2]+a*zdelta))
        vel.append((derivative*v[0],derivative*v[1],
                    derivative*v[2]+adot*zdelta))
    return pos,vel,'landed' if elapsed>=duration else 'landing'


def control_velocity_limited(p_ref,v_ref,p,v,kp_xy=1.2,kd_xy=0.40,
                             kp_z=1.0,kd_z=0.30,max_xy=0.60,max_z=0.38):
    """Axis-specific limits prevent horizontal errors from hiding Z saturation."""
    raw=(v_ref[0]+kp_xy*(p_ref[0]-p[0])+kd_xy*(v_ref[0]-v[0]),
         v_ref[1]+kp_xy*(p_ref[1]-p[1])+kd_xy*(v_ref[1]-v[1]),
         v_ref[2]+kp_z*(p_ref[2]-p[2])+kd_z*(v_ref[2]-v[2]))
    xy=clamp_norm(raw[:2],max_xy)
    return xy+(max(-max_z,min(max_z,raw[2])),)


def slew_velocity(previous,target,max_delta):
    """Limit per-sample control-vector change (m/s)."""
    return add(previous,clamp_norm(sub(target,previous),max_delta))


def control_velocity(p_ref, v_ref, p, v, kp=1.5, kd=0.65, limit=1.0):
    cmd = add(v_ref, add(scale(sub(p_ref, p), kp),
                         scale(sub(v_ref, v), kd)))
    return clamp_norm(cmd, limit)


def world_to_camera(p, origin, yaw):
    dx, dy, dz = sub(p, origin)
    c, s = math.cos(yaw), math.sin(yaw)
    return (c*dx + s*dy, -s*dx + c*dy, dz)


def camera_to_world(p, origin, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    x, y, z = p
    return (origin[0] + c*x - s*y, origin[1] + s*x + c*y,
            origin[2] + z)


def in_arena(p, xy=1.26, zmin=0.0, zmax=3.048):
    return abs(p[0]) <= xy and abs(p[1]) <= xy and zmin <= p[2] <= zmax
