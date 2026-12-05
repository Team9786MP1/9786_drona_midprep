"""Hardware-only rectangular arena and camera-volume checks (metres)."""
import math


MIN_FLIGHT_Z = 0.15   # m: lowest point any wave or transition stagger may command


def geometry_error(radius, amplitude, altitude, spacing_scale, envelope, n=4, stagger=0.25):
    """Bound line, ring, wave, and the team's 0.25 m transition stagger.

    n is the number of drones; the line's half-span comes from the same
    line_layout the mission flies (0.96 m for four drones, 0.32 m for two).
    """
    from .core import line_layout
    x, y, z = envelope
    if not all(math.isfinite(v) and v > 0 for v in envelope):
        return 'invalid camera flight envelope'
    line_half = max(abs(p[0]) for p in line_layout(int(n), spacing_scale=spacing_scale))
    if max(line_half, radius) + .10 > x + 1e-9:
        return 'line/ring plus tracking margin exceeds camera X envelope'
    if max(radius, amplitude) + .10 > y + 1e-9:
        return 'ring/wave plus tracking margin exceeds camera Y envelope'
    if not 0.0 <= stagger <= 0.25:
        return 'transfer_stagger_m must be between 0 and 0.25 m'
    if altitude + max(stagger, amplitude) + .05 > z + 1e-9:
        return 'wave/transition height exceeds camera Z envelope'
    if altitude - max(stagger, amplitude) < MIN_FLIGHT_Z - 1e-9:
        return 'wave/transition dip comes within %.2f m of the floor' % MIN_FLIGHT_Z
    return ''


def rectangular_problem(states, commands, references, limits, horizon):
    """Check present positions, references and linear predicted XY endpoints."""
    x, y = limits
    for drone, state in states.items():
        points = [state['p']]
        if drone in references:
            points.append(references[drone]['p'])
        for velocity in (state['v'], commands.get(drone, (0., 0., 0.))):
            points.append(tuple(p + horizon*v for p, v in zip(state['p'], velocity)))
        if any(not all(math.isfinite(a) for a in p[:2]) or abs(p[0]) > x or abs(p[1]) > y for p in points):
            return f'{drone}: rectangular arena boundary or predicted boundary violation'
    return ''


def rectangular_recovery(states, commands, references, limits, horizon, max_speed, margin=0.10):
    """Commands that steer every drone back inside the rectangle, or None ( then the caller holds ).

    rectangular_problem also fires when only the measured velocity points out of the arena. Zeroing every
    command then removes the position correction exactly when a drifting drone needs it ( 1 Dec: d1 slid from
    y +0.05 to +0.77 during take-off while the controller asked to return and safety sent zero ). A drone's
    request is kept, capped at max_speed, when its reference is inside, it is at most margin outside now, and
    the request's predicted endpoint is inside or less far outside than the drone is now.
    """
    x, y = limits

    def excess(p):
        return max(abs(p[0]) - x, 0.) + max(abs(p[1]) - y, 0.)

    out = {}
    for drone, state in states.items():
        p = state['p']
        ref = references.get(drone)
        c = commands.get(drone)
        if ref is None or c is None or not all(math.isfinite(a) for a in tuple(p) + tuple(c) + tuple(ref['p'])):
            return None
        if excess(ref['p']) > 0. or excess(p) > margin:
            return None
        speed = math.hypot(c[0], c[1])
        k = min(1., max_speed / speed) if speed > 1e-9 else 1.
        cmd = (c[0] * k, c[1] * k, c[2])
        end = tuple(a + horizon * b for a, b in zip(p, cmd))
        if excess(end) > 0. and excess(end) >= excess(p) - 1e-9:
            return None
        out[drone] = cmd
    return out

