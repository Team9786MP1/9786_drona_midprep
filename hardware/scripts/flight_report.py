#!/usr/bin/env python3
"""One-page report of a hardware run, printed and saved as report.txt in the run folder.

    python scripts/flight_report.py                 ( newest run with a take-off )
    python scripts/flight_report.py <results folder name or path>

Sections: settings the run used, event timeline around the flight, landing reason, per drone
positions ( take-off start -> landing start -> touchdown ), drift under control, tag detection before and during the flight,
battery, closest separation, and camera frame gaps.
Standard library + PyYAML only.
"""
import csv, glob, math, os, sys

import yaml

FLY_STATES = ('TAKEOFF', 'FLIGHT')


def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def pick_run(arg):
    if arg:
        path = arg if os.path.isdir(arg) else os.path.join('results', arg)
        if not os.path.exists(os.path.join(path, 'samples.csv')):
            sys.exit(f'{path} has no samples.csv')
        return path
    runs = sorted(glob.glob('results/hardware_*/events.csv'), key=os.path.getmtime, reverse=True)
    for e in runs:
        with open(e, newline='') as f:
            if any(r['category'] == 'bridge_state' and r['value'] == 'TAKEOFF' for r in csv.DictReader(f)):
                return os.path.dirname(e)
    sys.exit('No run with a take-off under results/')


def main():
    run = pick_run(sys.argv[1] if len(sys.argv) > 1 else '')
    out = []
    say = out.append
    events = list(csv.DictReader(open(os.path.join(run, 'events.csv'), newline='')))
    samples = list(csv.DictReader(open(os.path.join(run, 'samples.csv'), newline='')))
    cfg_path = os.path.join(run, 'hardware.yaml')
    cfg = yaml.safe_load(open(cfg_path)) if os.path.exists(cfg_path) else {}

    def first(value, category='bridge_state'):
        return min((float(r['t_rel']) for r in events if r['category'] == category and r['value'] == value), default=None)

    t0, t1, t2 = first('TAKEOFF'), first('LANDING'), first('LANDED')
    say(f'Run {os.path.basename(run)}')
    say(f'take-off {t0}  landing {t1}  landed {t2}')

    if cfg:
        b, m, q, c = cfg.get('bridge', {}), cfg.get('mission', {}), cfg.get('positioning', {}), cfg.get('collision', {})
        say('\nSettings')
        say('  drones   ' + '  '.join(f"d{i+1}=tag{d['marker_id']}@{d['ip']}" for i, d in enumerate(cfg.get('drones', []))))
        say(f"  mission  alt {m.get('altitude')} radius {m.get('circle_radius')} wave {m.get('wave_amplitude')} "
            f"spacing {m.get('spacing_scale')} mirror_x {m.get('mirror_x', False)} xy_limit {m.get('xy_limit')} z_limit {m.get('z_limit')}")
        say(f"  bridge   hold {b.get('takeoff_xy_hold_after_s')} s / {b.get('takeoff_xy_hold_min_height_m')} m  grace {b.get('flight_vision_grace_s')}"
            f"  telemetry {b.get('telemetry_max_age_s')}  kv {b.get('kv_xy')} ki {b.get('ki_xy')} tilt {b.get('max_tilt_deg')}")
        say(f"  tags     size {q.get('marker_size_m')} height {q.get('marker_height_m')} yaw_offset {q.get('marker_yaw_offset_deg')}"
            f"  arena x {q.get('arena_x')} y {q.get('arena_y')}  land_distance {c.get('land_distance', 0.35)}")

    if t0 is None:
        say('\nNo take-off in this run.')
    else:
        end = (t2 or t1 or t0) + 2.0
        say('\nTimeline ( key events, take-off -5 s to touchdown +2 s )')
        loc_count = {}
        for r in events:
            t = float(r['t_rel'])
            if not t0 - 5 <= t <= end:
                continue
            if r['category'] in ('bridge_state', 'safety_mode', 'emergency', 'mission_phase', 'onboard_mode', 'drone_link'):
                say(f"  {t:9.3f}  {r['category']:<14} {r['subject']:<6} {r['value']:<20} {r['detail'][:90]}")
            elif r['category'] == 'localization_phase' and r['value'] != 'TRACKING':
                key = r['detail'].split(':')[0] if 'no camera frame' not in r['detail'] else 'camera frame gap'
                loc_count[key] = loc_count.get(key, 0) + 1
        if loc_count:
            say('  tracking interruptions in that window: ' + ', '.join(f'{k} x{v}' for k, v in sorted(loc_count.items())))
        reason = next((r['detail'] for r in events if r['category'] == 'emergency'), None)
        say(f'\nLanding reason: {reason or "none recorded ( normal end or operator )"}')

    by = {}
    for r in samples:
        by.setdefault(r['drone_id'], []).append(r)

    def pos_at(rows, t):
        best = None
        for r in rows:
            if fnum(r['t_rel']) is not None and fnum(r['t_rel']) <= t and fnum(r['est_x']) is not None and r['valid'] in ('1', 'True', 'true'):
                best = r
        return (float(best['est_x']), float(best['est_y'])) if best else None

    say('\nPer drone')
    for d in sorted(by):
        rows = by[d]
        say(f'  {d}')
        if t0 is not None:
            a, bpos, cpos = pos_at(rows, t0), pos_at(rows, t1 or 1e9), pos_at(rows, t2 or 1e9)
            fmt = lambda p: '( lost )' if p is None else f'{p[0]:+.2f} {p[1]:+.2f}'
            say(f'    position  take-off {fmt(a)}  ->  landing start {fmt(bpos)}  ->  touchdown {fmt(cpos)}')
            if a and bpos:
                say(f'    drift under control {math.dist(a, bpos):.2f} m;  drift while landing '
                    + (f'{math.dist(bpos, cpos):.2f} m' if cpos else '( lost )'))
            pre = [r for r in rows if t0 - 30 <= (fnum(r['t_rel']) or -1e9) < t0]
            dur = [r for r in rows if t0 <= (fnum(r['t_rel']) or -1e9) <= (t1 or t2 or t0)]
            pct = lambda rs: f"{100.0 * sum(r['valid'] in ('1', 'True', 'true') for r in rs) / len(rs):.0f} %" if rs else 'n/a'
            say(f'    tag detected: 30 s before take-off {pct(pre)}, during flight {pct(dur)}')
            batt = [fnum(r['tel_battery']) for r in rows if fnum(r['tel_battery'])]
            if batt:
                say(f'    battery {max(batt):.2f} -> {min(batt):.2f} V')
            zs = [fnum(r['est_z']) for r in dur if fnum(r['est_z']) is not None]
            if zs:
                say(f'    highest {max(zs):.2f} m')

    if t0 is not None:
        seps = [fnum(r['min_separation_m']) for r in samples
                if t0 <= (fnum(r['t_rel']) or -1e9) <= (t1 or t2 or t0) and fnum(r['min_separation_m'])]
        if seps:
            say(f'\nClosest separation during flight: {min(seps):.2f} m')

    gaps = [float(r['t_rel']) for r in events if r['category'] == 'localization_phase' and 'no camera frame' in r['detail']]
    if gaps:
        span = max(float(r['t_rel']) for r in events) - min(float(r['t_rel']) for r in events)
        say(f'\nCamera frame gaps over 0.25 s: {len(gaps)} in {span:.0f} s ( {60.0 * len(gaps) / max(span, 1):.0f} per minute );'
            ' near 0 is healthy')
    else:
        say('\nCamera frame gaps over 0.25 s: none')

    text = '\n'.join(out)
    print(text)
    with open(os.path.join(run, 'report.txt'), 'w', newline='\n') as f:
        f.write(text + '\n')
    print(f'\nSaved {os.path.join(run, "report.txt")}')


if __name__ == '__main__':
    main()
