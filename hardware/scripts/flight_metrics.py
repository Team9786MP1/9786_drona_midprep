#!/usr/bin/env python3
"""Tuning numbers from one hardware flight log ( results/hardware_<time>/ ).

Reads samples.csv and events.csv ( standard library only, runs in Windows Python ) and prints, per drone and
axis, while the drone is airborne ( TAKEOFF or FLIGHT stage, at least 0.12 m above its start height ):

  offset   mean error ( target - position ): a steady push the loop does not remove
  rms      typical size of the error
  max      worst error
  swings/s how often the error changes sign: about 1 per second or more is an oscillation
  sat %    share of the time the roll / pitch stick sits at its limit ( the loop is out of authority )
  trend    error change per second over the airborne time: steadily growing means the loop pushes the wrong way

It also prints the lift-off kick ( sideways travel in the first 0.5 s after leaving the floor, before the camera
hold acts ) and the landing reason, then one suggestion per axis. The suggestions are rules of thumb: change one
value per flight and compare the next flight's numbers.

  python scripts\\flight_metrics.py                 ( newest run in results\\ )
  python scripts\\flight_metrics.py results\\hardware_20261130T175109_7e6a318aa5fd
"""
import csv
import glob
import math
import os
import sys


def number(value):
    try:
        x = float(value)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def load(folder):
    rows = list(csv.DictReader(open(os.path.join(folder, 'samples.csv'), newline='')))
    events_path = os.path.join(folder, 'events.csv')
    events = list(csv.DictReader(open(events_path, newline=''))) if os.path.exists(events_path) else []
    return rows, events


def config_value(folder, section, key, default):
    try:
        import yaml  # present in the team's Python; optional
        cfg = yaml.safe_load(open(os.path.join(folder, 'hardware.yaml')))
        return cfg[section].get(key, default)
    except Exception:  # noqa: BLE001
        return default


def drone_metrics(rows, drone, stick_limit):
    mine = [r for r in rows if r['drone_id'] == drone]
    ground = next((number(r['est_z']) for r in mine if r['bridge_state'] in ('IDLE', 'ARMING') and number(r['est_z']) is not None), 0.0)
    air = []
    last_xy = None
    for r in mine:
        t, x, y, z = (number(r[k]) for k in ('t_rel', 'est_x', 'est_y', 'est_z'))
        rx, ry = number(r['ref_x']), number(r['ref_y'])
        if r['bridge_state'] not in ('TAKEOFF', 'FLIGHT') or None in (t, x, y, z, rx, ry):
            continue
        if z - ground < 0.12:
            continue
        if last_xy == (x, y):          # same camera estimate repeated between frames: count each once
            continue
        last_xy = (x, y)
        air.append((t, rx - x, ry - y, number(r['stick_roll']), number(r['stick_pitch'])))
    out = {'samples': len(air)}
    if len(air) < 5:
        return out
    duration = max(1e-6, air[-1][0] - air[0][0])
    out['airborne_s'] = duration
    for axis, i, stick_i in (('x', 1, 3), ('y', 2, 4)):
        errors = [a[i] for a in air]
        sticks = [a[stick_i] for a in air if a[stick_i] is not None]
        n = len(errors)
        mean = sum(errors) / n
        rms = math.sqrt(sum(e * e for e in errors) / n)
        signs = sum(1 for a, b in zip(errors, errors[1:]) if (a > 0.02 and b < -0.02) or (a < -0.02 and b > 0.02))
        # least-squares slope of |error| over time
        ts = [a[0] for a in air]
        tm = sum(ts) / n
        mags = [abs(e) for e in errors]
        mm = sum(mags) / n
        den = sum((t - tm) ** 2 for t in ts) or 1e-9
        trend = sum((t - tm) * (m - mm) for t, m in zip(ts, mags)) / den
        sat = (sum(1 for s in sticks if abs(s - 1500) >= stick_limit - 2) / len(sticks)) if sticks else 0.0
        out[axis] = {'offset': mean, 'rms': rms, 'max': max(mags), 'swings': signs / duration,
                     'sat': sat, 'trend': trend}
    return out


def liftoff_kick(rows, drone):
    mine = [r for r in rows if r['drone_id'] == drone]
    ground = next((number(r['est_z']) for r in mine if r['bridge_state'] in ('IDLE', 'ARMING') and number(r['est_z']) is not None), None)
    if ground is None:
        return None
    start = None
    previous = None
    for r in mine:
        t, x, y, z = (number(r[k]) for k in ('t_rel', 'est_x', 'est_y', 'est_z'))
        if None in (t, x, y, z) or r['bridge_state'] not in ('TAKEOFF', 'FLIGHT'):
            continue
        if (x, y, z) == previous:      # a frozen estimate ( drone not seen ) says nothing about the kick
            continue
        previous = (x, y, z)
        if r.get('valid', '1') != '1':
            continue
        if start is None and z - ground >= 0.03:
            start = (t, x, y)
        elif start is not None and t - start[0] >= 0.5:
            span = t - start[0]
            if span > 0.6:      # tracking gap across the end of the window: the 0.5 s figure is not measured
                return None, span, x - start[1], y - start[2]
            return math.hypot(x - start[1], y - start[2]), span, x - start[1], y - start[2]
    return None


def suggest(axis_name, m, airborne_s):
    if airborne_s < 3.0:
        return 'too short to judge ( needs 3 s or more airborne ): fix what ended the flight first'
    if m['trend'] > 0.05 and m['max'] > 0.12:
        return 'error keeps growing: the loop pushes the wrong way on this axis ( check roll_sign / pitch_sign )'
    if airborne_s < 5.0:
        return 'flight too short to tune gains: fix what ended it first'
    if m['sat'] > 0.30 or abs(m['offset']) > 0.12:
        return ('leans at its limit or sits far off: calibration, trim or mechanics, not a gain '
                '( check level reading, props, motors, weight balance )')
    if m['swings'] >= 0.8 and m['rms'] > 0.05:
        return 'oscillates: lower bridge.kv_xy by 25% ( or raise controller.kd_xy by 0.1 )'
    if abs(m['offset']) > 0.05:
        return 'steady offset: raise bridge.ki_xy by 50% ( 0.6 -> 0.9 )'
    if m['rms'] > 0.08:
        return 'slow wandering: raise controller.kp_xy by 25% ( 1.2 -> 1.5 )'
    return 'good: leave the gains'


def main():
    if len(sys.argv) > 1:
        folder = sys.argv[1]
    else:
        # Only run folders that hold a log ( results\ also holds config copies named hardware_*.yaml ), newest last.
        runs = sorted((d for d in glob.glob(os.path.join('results', 'hardware_*'))
                       if os.path.isfile(os.path.join(d, 'samples.csv'))), key=os.path.getmtime)
        if not runs:
            print('No results\\hardware_* folder found. Run from C:\\pluto\\IIT_9786.')
            return 1
        folder = runs[-1]
    rows, events = load(folder)
    stick_limit = float(config_value(folder, 'bridge', 'stick_limit', 150))
    print('Run:', os.path.basename(folder.rstrip('\\/')))
    print('roll_sign %s  pitch_sign %s  kp_xy %s  kd_xy %s  kv_xy %s  ki_xy %s' % (
        config_value(folder, 'bridge', 'roll_sign', '?'), config_value(folder, 'bridge', 'pitch_sign', '?'),
        config_value(folder, 'controller', 'kp_xy', '?'), config_value(folder, 'controller', 'kd_xy', '?'),
        config_value(folder, 'bridge', 'kv_xy', '?'), config_value(folder, 'bridge', 'ki_xy', '?')))
    for e in events:
        if e['category'] in ('emergency', 'bridge_state') and e['value'] in ('EMERGENCY LANDING', 'LANDING', 'TAKEOFF', 'FLIGHT', 'LANDED'):
            print('  %8s s  %-12s %-4s %s %s' % (e['t_rel'], e['category'], e['subject'], e['value'], e['detail']))
    reasons = [e['detail'] for e in events if e['category'] == 'emergency' or (e['category'] == 'onboard_mode' and e['value'] == 'ONBOARD_LANDING')]
    print('Landing reason:', reasons[0] if reasons else 'none recorded ( full duration or still flying )')
    drones = sorted({r['drone_id'] for r in rows})
    for d in drones:
        kick = liftoff_kick(rows, d)
        m = drone_metrics(rows, d, stick_limit)
        print('\n%s  airborne samples %d%s' % (d, m['samples'], ('  over %.1f s' % m['airborne_s']) if 'airborne_s' in m else ''))
        if kick and kick[0] is None:
            print('  lift-off kick: not measurable ( tracking gap; next valid sample after %.2f s: dx %+.2f dy %+.2f )'
                  % (kick[1], kick[2], kick[3]))
        elif kick:
            print('  lift-off kick: %.2f m in %.2f s ( dx %+.2f  dy %+.2f )%s' % (
                kick[0], kick[1], kick[2], kick[3], '  <- large: check this drone mechanically' if kick[0] > 0.15 else ''))
        if 'x' not in m:
            print('  too little airborne data for tuning numbers')
            continue
        for axis in ('x', 'y'):
            a = m[axis]
            print('  %s: offset %+.3f  rms %.3f  max %.3f m | swings %.1f/s | stick at limit %3.0f%% | trend %+.3f m/s'
                  % (axis, a['offset'], a['rms'], a['max'], a['swings'], 100 * a['sat'], a['trend']))
            print('     -> %s' % suggest(axis, a, m['airborne_s']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
