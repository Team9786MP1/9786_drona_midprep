#!/usr/bin/env python3
"""Localization error and drift correction from a dashboard Export CSV.

    python3 dash_analyze.py swarm_telemetry_<date>.csv
    python3 dash_analyze.py central.csv hybrid.csv     # compare two runs
    python3 dash_analyze.py aruco.csv whycon.csv       # compare the two marker methods

Works for both architectures (architecture:=central or architecture:=hybrid)
and every camera method (vision_mode:=aruco, whycon or opencv); the method is
read from the export's `vision` column and shown in the comparison.
Both localize the same way, from /swarm/estimated_state; in hybrid the
target slot is the one each drone agent reports in /swarm/peer_state.

Needs the updated dashboard, whose export has the est_*, loc_err_* and tgt_*
columns. For every drone it reports:

  Localization (camera position vs Gazebo ground truth)
    rms / 95 % / max error, constant offset (bias) in x, y, z,
    camera delay (the time shift that best lines the camera up with truth),
    error with that delay removed, and the drift rate: how fast the offset
    grows over the flight (cm per minute; near zero = no drift).

  Drift correction (true position vs target)
    rms / 95 % / max distance from the slot, per mission phase.

Writes <name>_summary.csv and <name>_errors.png next to the input.
"""
import re
import sys
from pathlib import Path

import numpy as np
import pandas as pd


def rms(a):
    a = np.asarray(a, float)
    a = a[np.isfinite(a)]
    return float(np.sqrt(np.mean(a ** 2))) if len(a) else float('nan')


def architecture(d):
    if 'architecture' in d.columns:
        a = d.architecture.dropna().astype(str)
        a = a[a != '']
        if len(a):
            return a.mode().iat[0]
    return 'unknown'


def method(d):
    if 'vision' in d.columns:
        v = d.vision.dropna().astype(str)
        v = v[v != '']
        if len(v):
            return v.mode().iat[0]
    return 'unknown'


def analyze(path):
    path = Path(path).expanduser()
    d = pd.read_csv(path)
    arch, vision = architecture(d), method(d)
    print(f'\n===== {path.name}  (architecture: {arch}, localization: {vision}) =====')
    ids = sorted({m.group(1) for c in d.columns for m in [re.match(r'(d\d+)_est_x$', c)] if m},
                 key=lambda s: int(s[1:]))
    if not ids:
        sys.exit('no est_* columns: export the CSV from the updated dashboard')
    t = d.sim_time.values
    flying_rows = []
    out = []
    for i in ids:
        ok = (d[f'{i}_est_valid'] == 1) & (d[f'{i}_z'] > 0.3)
        g = d[ok]
        if len(g) < 20:
            continue
        tt = g.sim_time.values
        ex = g[f'{i}_est_x'] - g[f'{i}_x']
        ey = g[f'{i}_est_y'] - g[f'{i}_y']
        ez = g[f'{i}_est_z'] - g[f'{i}_z']
        exy = np.hypot(ex, ey)
        # camera delay: shift truth back in time until it best matches the camera
        lags = np.arange(0, 1.0, 0.01)
        tx, ty = d[f'{i}_x'].values, d[f'{i}_y'].values
        good = np.isfinite(tx) & np.isfinite(ty)
        best = min(lags, key=lambda L: rms(np.hypot(g[f'{i}_est_x'] - np.interp(tt - L, t[good], tx[good]),
                                                    g[f'{i}_est_y'] - np.interp(tt - L, t[good], ty[good]))))
        exy_nodelay = np.hypot(g[f'{i}_est_x'] - np.interp(tt - best, t[good], tx[good]),
                               g[f'{i}_est_y'] - np.interp(tt - best, t[good], ty[good]))
        minutes = (tt - tt[0]) / 60.0
        drift = [100 * np.polyfit(minutes, e, 1)[0] if minutes[-1] > 0.2 else float('nan') for e in (ex, ey, ez)]
        row = {'drone': i, 'samples': len(g),
               'loc_rms_xy_cm': 100 * rms(exy), 'loc_p95_xy_cm': 100 * np.nanpercentile(exy, 95),
               'loc_max_xy_cm': 100 * np.nanmax(exy), 'loc_rms_z_cm': 100 * rms(ez),
               'bias_x_cm': 100 * ex.mean(), 'bias_y_cm': 100 * ey.mean(), 'bias_z_cm': 100 * ez.mean(),
               'camera_delay_ms': 1000 * best, 'loc_rms_xy_no_delay_cm': 100 * rms(exy_nodelay),
               'drift_x_cm_per_min': drift[0], 'drift_y_cm_per_min': drift[1], 'drift_z_cm_per_min': drift[2],
               'mean_confidence': g[f'{i}_est_conf'].mean()}
        if f'{i}_track_err_xy' in d.columns and g[f'{i}_track_err_xy'].notna().any():
            row.update({'track_rms_xy_cm': 100 * rms(g[f'{i}_track_err_xy']),
                        'track_p95_xy_cm': 100 * np.nanpercentile(g[f'{i}_track_err_xy'], 95),
                        'track_max_xy_cm': 100 * np.nanmax(g[f'{i}_track_err_xy']),
                        'track_rms_z_cm': 100 * rms(g[f'{i}_track_err_z'])})
        out.append(row)
        flying_rows.append(pd.DataFrame({'t': tt, 'drone': i, 'exy': exy, 'ez': ez, 'phase': g.get('phase', ''),
                                         'track': g.get(f'{i}_track_err_xy', np.nan)}))
    if not out:
        print('no flying samples with a valid camera estimate (was vision_mode:=aruco or whycon used?)')
        return None
    s = pd.DataFrame(out).set_index('drone')
    pd.set_option('display.width', 220)
    print('\nPer drone (while flying)\n')
    print(s.round(2).T.to_string())
    f = pd.concat(flying_rows)
    if 'phase' in d.columns:
        ph = f.groupby('phase').agg(samples=('exy', 'size'),
                                    loc_rms_xy_cm=('exy', lambda a: 100 * rms(a)),
                                    loc_rms_z_cm=('ez', lambda a: 100 * rms(a)),
                                    track_rms_xy_cm=('track', lambda a: 100 * rms(a)))
        print('\nBy mission phase (all drones)\n')
        print(ph.round(2).to_string())
    summary = path.with_name(path.stem + '_summary.csv')
    s.round(3).to_csv(summary)
    print(f'\nsaved {summary}')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 3, figsize=(13, 3.6))
        for i, g in f.groupby('drone'):
            ax[0].plot(g.t, 100 * g.exy, lw=0.7, label=i)
            ax[1].plot(g.t, 100 * g.ez, lw=0.7)
            ax[2].plot(g.t, 100 * g.track, lw=0.7)
        ax[0].set_title('Localization error, horizontal (cm)')
        ax[1].set_title('Localization error, height (cm)')
        ax[2].set_title('Distance from target slot (cm)')
        for a in ax:
            a.set_xlabel('simulation time (s)')
            a.grid(alpha=0.3)
        ax[0].legend(fontsize=7)
        plt.tight_layout()
        png = path.with_name(path.stem + '_errors.png')
        plt.savefig(png, dpi=150)
        print(f'saved {png}')
    except ImportError:
        print('matplotlib not installed: no plot')
    a = f.dropna(subset=['exy'])
    return {'file': path.name, 'architecture': arch, 'localization': vision, 'drones': len(s), 'samples': len(a),
            'loc_rms_xy_cm': 100 * rms(a.exy), 'loc_p95_xy_cm': 100 * np.nanpercentile(a.exy, 95),
            'loc_max_xy_cm': 100 * np.nanmax(a.exy), 'loc_rms_z_cm': 100 * rms(a.ez),
            'bias_z_cm': float(s.bias_z_cm.mean()), 'camera_delay_ms': float(s.camera_delay_ms.mean()),
            'max_drift_xy_cm_per_min': float(np.nanmax(np.abs(s[['drift_x_cm_per_min', 'drift_y_cm_per_min']].values))),
            'track_rms_xy_cm': 100 * rms(a.track)}


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    results = [r for r in (analyze(p) for p in sys.argv[1:]) if r]
    if not results:
        sys.exit('nothing to analyse')
    if len(results) > 1:
        c = pd.DataFrame(results).set_index('file')
        print('\n===== Comparison (all drones, while flying) =====\n')
        print(c.round(2).T.to_string())
        out = Path(sys.argv[1]).expanduser().with_name('localization_comparison.csv')
        c.round(3).to_csv(out)
        print(f'\nsaved {out}')


if __name__ == '__main__':
    main()
