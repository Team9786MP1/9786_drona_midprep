#!/usr/bin/env python3
"""Graphs of one hardware run for the performance report ( PNG files + a summary table ).

    python scripts/plot_run.py                    ( newest run with a take-off )
    python scripts/plot_run.py <results folder name or path>

Writes <run>/plots/:
  position_<d>.png      x, y, z: measured ( camera ) vs reference, mission phases shaded
  error.png             horizontal and vertical position error of every drone
  velocity_<d>.png      measured vs reference velocity, x / y / z
  acceleration.png      horizontal and vertical acceleration ( from the measured velocity,
                        smoothed over 0.25 s: the log has no accelerometer column )
  separation.png        distance of every drone pair, with the 0.35 m landing line
  topview.png           XY tracks of all drones over the reference tracks
  summary.csv           per drone and phase: rms / max error, mean speed, closest separation
Needs matplotlib ( pip install matplotlib ) and PyYAML.
"""
import csv, glob, math, os, sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt   # noqa: E402

PHASE_COLOURS = {'takeoff': '#dde6f5', 'stabilize': '#e3f1df', 'formation': '#f6ecd9', 'line_wave': '#efe0f2',
                 'circle': '#efe0f2', 'wave': '#efe0f2', 'transfer': '#f3e3e3', 'landing': '#e8e8e8',
                 'emergency_landing': '#f6d6d6'}


def f(v):
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def pick_run(arg):
    if arg:
        path = arg if os.path.isdir(arg) else os.path.join('results', arg)
        if not os.path.exists(os.path.join(path, 'samples.csv')):
            sys.exit(f'{path} has no samples.csv')
        return path
    for e in sorted(glob.glob('results/hardware_*/events.csv'), key=os.path.getmtime, reverse=True):
        with open(e, newline='') as fh:
            if any(r['category'] == 'bridge_state' and r['value'] == 'TAKEOFF' for r in csv.DictReader(fh)):
                return os.path.dirname(e)
    sys.exit('No run with a take-off under results/')


def shade(ax, spans):
    for p, a, b in spans:
        ax.axvspan(a, b, color=PHASE_COLOURS.get(p, '#f0f0f0'), lw=0, zorder=0)


def main():
    run = pick_run(sys.argv[1] if len(sys.argv) > 1 else '')
    events = list(csv.DictReader(open(os.path.join(run, 'events.csv'), newline='')))
    rows = list(csv.DictReader(open(os.path.join(run, 'samples.csv'), newline='')))
    t_take = min((float(r['t_rel']) for r in events if r['category'] == 'bridge_state' and r['value'] == 'TAKEOFF'), default=None)
    t_end = max((float(r['t_rel']) for r in events if r['category'] == 'bridge_state' and r['value'] == 'LANDED'), default=None)
    if t_take is None:
        sys.exit('No take-off in this run')
    t_lo, t_hi = t_take - 1.0, (t_end or max(f(r['t_rel']) for r in rows)) + 1.0
    rows = [r for r in rows if f(r['t_rel']) is not None and t_lo <= f(r['t_rel']) <= t_hi]
    out = os.path.join(run, 'plots')
    os.makedirs(out, exist_ok=True)
    tz = lambda r: f(r['t_rel']) - t_take          # time from take-off

    # mission phase spans from the samples ( phase column )
    spans, cur, start = [], None, None
    for r in rows:
        p = r['phase'] or ''
        if p != cur:
            if cur:
                spans.append((cur, start, tz(r)))
            cur, start = p, tz(r)
    if cur and rows:
        spans.append((cur, start, tz(rows[-1])))

    drones = sorted({r['drone_id'] for r in rows})
    by = {d: [r for r in rows if r['drone_id'] == d] for d in drones}
    valid = lambda r: r['valid'] in ('1', 'True', 'true')

    for d in drones:
        rs = by[d]
        fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
        for ax, k in zip(axes, 'xyz'):
            shade(ax, spans)
            ax.plot([tz(r) for r in rs if f(r['ref_' + k]) is not None], [f(r['ref_' + k]) for r in rs if f(r['ref_' + k]) is not None],
                    '--', color='#555555', lw=1.2, label='reference')
            ax.plot([tz(r) for r in rs if valid(r) and f(r['est_' + k]) is not None],
                    [f(r['est_' + k]) for r in rs if valid(r) and f(r['est_' + k]) is not None], color='#1f5fbf', lw=1.4, label='measured')
            ax.set_ylabel(f'{k} [m]'); ax.grid(alpha=.3)
        axes[0].legend(loc='upper right', fontsize=8); axes[0].set_title(f'{d}: position, measured vs reference')
        axes[-1].set_xlabel('time from take-off [s]')
        fig.tight_layout(); fig.savefig(os.path.join(out, f'position_{d}.png'), dpi=130); plt.close(fig)

        fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
        for ax, k in zip(axes, 'xyz'):
            shade(ax, spans)
            ax.plot([tz(r) for r in rs if f(r['ref_v' + k]) is not None], [f(r['ref_v' + k]) for r in rs if f(r['ref_v' + k]) is not None],
                    '--', color='#555555', lw=1.2, label='reference')
            ax.plot([tz(r) for r in rs if valid(r) and f(r['est_v' + k]) is not None],
                    [f(r['est_v' + k]) for r in rs if valid(r) and f(r['est_v' + k]) is not None], color='#c0392b', lw=1.2, label='measured')
            ax.set_ylabel(f'v{k} [m/s]'); ax.grid(alpha=.3)
        axes[0].legend(loc='upper right', fontsize=8); axes[0].set_title(f'{d}: velocity, measured vs reference')
        axes[-1].set_xlabel('time from take-off [s]')
        fig.tight_layout(); fig.savefig(os.path.join(out, f'velocity_{d}.png'), dpi=130); plt.close(fig)

        # Attitude and battery as the flight controller reported them ( MSP telemetry, ~10 Hz ).
        tel = [(k, lab) for k, lab in (('tel_roll', 'roll [deg]'), ('tel_pitch', 'pitch [deg]'), ('tel_yaw', 'yaw [deg]'),
                                      ('tel_battery', 'battery [V]')) if k in rs[0] and any(f(r[k]) is not None for r in rs)]
        if tel:
            fig, axes = plt.subplots(len(tel), 1, figsize=(9, 1.9 * len(tel) + .8), sharex=True, squeeze=False)
            for ax, (k, lab) in zip(axes[:, 0], tel):
                shade(ax, spans)
                ax.plot([tz(r) for r in rs if f(r[k]) is not None], [f(r[k]) for r in rs if f(r[k]) is not None],
                        color='#2e7d32', lw=1.2)
                ax.set_ylabel(lab); ax.grid(alpha=.3)
            axes[0, 0].set_title(f'{d}: attitude and battery ( flight-controller telemetry )')
            axes[-1, 0].set_xlabel('time from take-off [s]')
            fig.tight_layout(); fig.savefig(os.path.join(out, f'attitude_{d}.png'), dpi=130); plt.close(fig)

    fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    for ax, k, lab in ((axes[0], 'err_xy', 'horizontal error [m]'), (axes[1], 'err_z', 'vertical error [m]')):
        shade(ax, spans)
        for d in drones:
            pts = [(tz(r), abs(f(r[k]))) for r in by[d] if valid(r) and f(r[k]) is not None]
            if pts:
                ax.plot(*zip(*pts), lw=1.2, label=d)
        ax.set_ylabel(lab); ax.grid(alpha=.3)
    axes[0].legend(fontsize=8); axes[0].set_title('Position error ( distance from the reference )')
    axes[-1].set_xlabel('time from take-off [s]')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'error.png'), dpi=130); plt.close(fig)

    def accel(rs):
        pts = [(f(r['t_rel']), f(r['est_vx']), f(r['est_vy']), f(r['est_vz'])) for r in rs
               if valid(r) and None not in (f(r['est_vx']), f(r['est_vy']), f(r['est_vz']))]
        res = []
        for i, (t, *_v) in enumerate(pts):
            j = next((k for k in range(i, -1, -1) if t - pts[k][0] >= 0.25), None)
            if j is None:
                continue
            dt = t - pts[j][0]
            ax_, ay_, az_ = ((pts[i][n] - pts[j][n]) / dt for n in (1, 2, 3))
            res.append((t - t_take, math.hypot(ax_, ay_), az_))
        return res

    fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    for d in drones:
        a = accel(by[d])
        if a:
            axes[0].plot([p[0] for p in a], [p[1] for p in a], lw=1.1, label=d)
            axes[1].plot([p[0] for p in a], [p[2] for p in a], lw=1.1, label=d)
    for ax, lab in ((axes[0], 'horizontal accel [m/s²]'), (axes[1], 'vertical accel [m/s²]')):
        shade(ax, spans); ax.set_ylabel(lab); ax.grid(alpha=.3)
    axes[0].legend(fontsize=8); axes[0].set_title('Acceleration ( from measured velocity, 0.25 s difference )')
    axes[-1].set_xlabel('time from take-off [s]')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'acceleration.png'), dpi=130); plt.close(fig)

    # pairwise separation from the logged positions ( same timestamp rows )
    stamp = {}
    for r in rows:
        if valid(r) and None not in (f(r['est_x']), f(r['est_y']), f(r['est_z'])):
            stamp.setdefault(r['t_rel'], {})[r['drone_id']] = (f(r['est_x']), f(r['est_y']), f(r['est_z']))
    fig, ax = plt.subplots(figsize=(9, 3.6))
    shade(ax, spans)
    closest = {}
    for i, a in enumerate(drones):
        for b in drones[i + 1:]:
            pts = sorted((float(t) - t_take, math.dist(p[a], p[b])) for t, p in stamp.items() if a in p and b in p)
            if pts:
                ax.plot(*zip(*pts), lw=1.2, label=f'{a}-{b}')
                closest[f'{a}-{b}'] = min(p[1] for p in pts)
    ax.axhline(0.35, color='#c0392b', ls='--', lw=1, label='0.35 m landing')
    ax.set_ylabel('separation [m]'); ax.set_xlabel('time from take-off [s]'); ax.grid(alpha=.3)
    ax.legend(fontsize=8, ncol=4); ax.set_title('Inter-drone separation')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'separation.png'), dpi=130); plt.close(fig)

    fig, ax = plt.subplots(figsize=(7, 6))
    for d in drones:
        ref = [(f(r['ref_x']), f(r['ref_y'])) for r in by[d] if f(r['ref_x']) is not None and f(r['ref_y']) is not None]
        est = [(f(r['est_x']), f(r['est_y'])) for r in by[d] if valid(r) and f(r['est_x']) is not None and f(r['est_y']) is not None
               and r['bridge_state'] in ('TAKEOFF', 'FLIGHT', 'LANDING')]
        line, = ax.plot(*zip(*est), lw=1.2, label=f'{d} measured') if est else (None,)
        if ref:
            ax.plot(*zip(*ref), '--', lw=1, color=line.get_color() if line else None, alpha=.7, label=f'{d} reference')
        if est:
            ax.plot(*est[0], 'o', color=line.get_color()); ax.plot(*est[-1], 'x', color=line.get_color())
    ax.set_aspect('equal'); ax.grid(alpha=.3); ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
    ax.set_title('Top view ( o = take-off, x = last tracked point )'); ax.legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(out, 'topview.png'), dpi=130); plt.close(fig)

    with open(os.path.join(out, 'summary.csv'), 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['drone', 'phase', 'samples', 'rms_err_xy_m', 'max_err_xy_m', 'rms_err_z_m', 'max_err_z_m', 'mean_speed_mps'])
        for d in drones:
            for p in sorted({r['phase'] for r in by[d] if r['phase']}):
                rs = [r for r in by[d] if r['phase'] == p and valid(r) and f(r['err_xy']) is not None]
                if not rs:
                    continue
                exy = [abs(f(r['err_xy'])) for r in rs]; ez = [abs(f(r['err_z'] or 0) or 0) for r in rs]
                sp = [math.hypot(f(r['est_vx']) or 0, f(r['est_vy']) or 0) for r in rs]
                w.writerow([d, p, len(rs), f'{math.sqrt(sum(e * e for e in exy) / len(exy)):.3f}', f'{max(exy):.3f}',
                            f'{math.sqrt(sum(e * e for e in ez) / len(ez)):.3f}', f'{max(ez):.3f}', f'{sum(sp) / len(sp):.3f}'])
        for pair, dmin in closest.items():
            w.writerow([pair, 'closest separation', '', f'{dmin:.3f}', '', '', '', ''])
    print(f'Plots and summary.csv written to {out}')
    for name in sorted(os.listdir(out)):
        print('  ' + name)


if __name__ == '__main__':
    main()
