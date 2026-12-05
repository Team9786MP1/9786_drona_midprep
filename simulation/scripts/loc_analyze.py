#!/usr/bin/env python3
"""Localization error: camera-estimated position vs Gazebo ground truth.

    python3 loc_analyze.py ~/drona_logs/localization.csv

For every camera estimate the true position of the same drone is taken at
the moment the frame was captured (the estimate's time stamp), interpolated
between truth samples. The difference is the localization error. A second
comparison uses the arrival time instead, which adds the camera delay.

Prints tables and writes <input>_summary.csv and <input>_error.png next to
the input file. Works for both architectures; the CSV's architecture column
(central / hybrid) is printed with the results.
"""
import sys
from pathlib import Path

import numpy as np
import pandas as pd


def main():
    path = Path(sys.argv[1] if len(sys.argv) > 1 else '~/drona_logs/localization.csv').expanduser()
    d = pd.read_csv(path)
    truth = d[d.source == 'truth'].sort_values('recv_time')
    cam = d[(d.source == 'camera') & (d.valid == 1)].copy()
    rows = []
    for drone, c in cam.groupby('drone'):
        t = truth[truth.drone == drone]
        if len(t) < 2:
            continue
        tt = t.recv_time.values
        for when in ('stamp', 'recv_time'):
            for ax in 'xyz':
                c[f'true_{ax}_{when}'] = np.interp(c[when].values, tt, t[ax].values)
        c = c[(c.stamp >= tt[0]) & (c.stamp <= tt[-1])]
        rows.append(c)
    if not rows:
        sys.exit('no matching camera and truth samples; check that both topics were recorded')
    e = pd.concat(rows)
    for when in ('stamp', 'recv_time'):
        e[f'ex_{when}'] = e.x - e[f'true_x_{when}']
        e[f'ey_{when}'] = e.y - e[f'true_y_{when}']
        e[f'ez_{when}'] = e.z - e[f'true_z_{when}']
        e[f'exy_{when}'] = np.hypot(e[f'ex_{when}'], e[f'ey_{when}'])
    e['flying'] = e.true_z_stamp > 0.3
    f = e[e.flying]
    if f.empty:
        f = e

    def stats(g):
        return pd.Series({
            'samples': len(g),
            'bias_x_cm': 100 * g.ex_stamp.mean(), 'bias_y_cm': 100 * g.ey_stamp.mean(), 'bias_z_cm': 100 * g.ez_stamp.mean(),
            'rms_xy_cm': 100 * np.sqrt((g.exy_stamp ** 2).mean()), 'rms_z_cm': 100 * np.sqrt((g.ez_stamp ** 2).mean()),
            'p95_xy_cm': 100 * g.exy_stamp.quantile(0.95), 'max_xy_cm': 100 * g.exy_stamp.max(),
            'max_z_cm': 100 * g.ez_stamp.abs().max(),
            'rms_xy_with_delay_cm': 100 * np.sqrt((g.exy_recv_time ** 2).mean()),
            'mean_delay_ms': 1000 * (g.recv_time - g.stamp).mean(),
            'mean_confidence': g.confidence.mean()})

    per_drone = f.groupby('drone').apply(stats)
    per_drone.loc['all'] = stats(f)
    per_phase = f.groupby('phase').apply(stats)
    pd.set_option('display.width', 200)
    arch = (', '.join(sorted(set(d.architecture.dropna().astype(str)) - {''}))
            if 'architecture' in d.columns else 'unknown')
    print(f'\nLocalization error while flying (camera estimate vs ground truth at frame time), architecture: {arch}\n')
    print(per_drone.round(2).to_string())
    print('\nBy mission phase\n')
    print(per_phase.round(2).to_string())
    out = path.with_name(path.stem + '_summary.csv')
    pd.concat({'drone': per_drone, 'phase': per_phase}).round(3).to_csv(out)
    print(f'\nsaved {out}')

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 3, figsize=(12, 3.6))
        for drone, g in f.groupby('drone'):
            ax[0].plot(g.stamp, 100 * g.exy_stamp, lw=0.7, label=drone)
            ax[1].plot(g.stamp, 100 * g.ez_stamp, lw=0.7, label=drone)
        ax[0].set_title('Horizontal error (cm)'); ax[0].set_xlabel('time (s)'); ax[0].legend(fontsize=7)
        ax[1].set_title('Height error (cm)'); ax[1].set_xlabel('time (s)')
        sc = ax[2].scatter(f.true_x_stamp, f.true_y_stamp, c=100 * f.exy_stamp, s=3, cmap='viridis')
        fig.colorbar(sc, ax=ax[2], label='horizontal error (cm)')
        ax[2].set_title('Error across the arena'); ax[2].set_xlabel('x (m)'); ax[2].set_ylabel('y (m)'); ax[2].set_aspect('equal')
        plt.tight_layout()
        png = path.with_name(path.stem + '_error.png')
        plt.savefig(png, dpi=150)
        print(f'saved {png}')
    except ImportError:
        print('matplotlib not installed: no plot')


if __name__ == '__main__':
    main()
