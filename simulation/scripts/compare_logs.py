#!/usr/bin/env python3
"""Compare flight_logger runs side by side (e.g. central vs hybrid in Gazebo).

    python3 scripts/compare_logs.py ~/drona_logs/compare/central ~/drona_logs/compare/hybrid

Each argument is a run folder (holding summary.json) or a folder of runs.
Numbers per phase are averaged over the drones. Smaller is better for every
error; larger is better for separation and valid fraction.
"""
import json
import sys
from pathlib import Path

PHASES = ('line_formation', 'line_wave', 'to_circle', 'circle_wave')


def runs(args):
    found = []
    for a in args:
        p = Path(a).expanduser()
        if (p / 'summary.json').is_file():
            found.append(p)
        elif p.is_dir():
            found += sorted(q.parent for q in p.glob('*/summary.json'))
    return found


def mean(values):
    values = [v for v in values if isinstance(v, (int, float))]
    return sum(values) / len(values) if values else None


def cm(v):
    return '–' if v is None else f'{100 * v:.1f} cm'


def ms(v):
    return '–' if v is None else f'{1000 * v:.0f} ms'


def main():
    folders = runs(sys.argv[1:])
    if not folders:
        sys.exit(__doc__)
    data = []
    for f in folders:
        try:
            # label: architecture folder / run folder, e.g. central/simulation_20261117_040512
            data.append((f'{f.parent.name}/{f.name}', json.loads((f / 'summary.json').read_text())))
        except (OSError, ValueError) as exc:
            print(f'skipping {f}: {exc}')
    names = [n for n, _ in data]
    rows = []

    def row(label, values):
        rows.append((label, values))

    row('flight time', [f"{s.get('flight_seconds', 0):.0f} s" for _, s in data])
    row('valid camera samples', [f"{100 * (mean([d.get('valid_fraction') for d in s['overall'].values()]) or 0):.1f} %"
                                 for _, s in data])
    row('min separation', [('–' if not s.get('minimum_separation') else
                            f"{s['minimum_separation']['distance_m']:.2f} m ({s['minimum_separation']['phase']})")
                           for _, s in data])
    for phase in PHASES:
        got = [s['phases'].get(phase) for _, s in data]
        if not any(got):
            continue
        row(f'**{phase}**', [''] * len(data))
        row('  error xy (RMS)', [cm(g and mean([d.get('rmse_xy_m') for d in g['drones'].values()])) for g in got])
        row('  error z (RMS)', [cm(g and mean([d.get('rmse_z_m') for d in g['drones'].values()])) for g in got])
        row('  worst error', [cm(g and max([d.get('max_error_m', 0) for d in g['drones'].values()] or [0])) for g in got])
        row('  formation shape error', [cm(g and g.get('formation_rmse_m')) for g in got])
        row('  timing spread between drones', [ms(g and g.get('sync_spread_s')) for g in got])
        row('  velocity disagreement', [cm(g and g.get('velocity_disagreement_mps')).replace('cm', 'cm/s') for g in got])
    for key in ('safety_mode', 'agent_intent', 'emergency', 'collision_level'):
        values = [s.get('event_counts', {}).get(key) for _, s in data]
        if any(values):
            row(f'{key} changes', ['–' if v is None else str(v) for v in values])

    width = max(len(r[0]) for r in rows) + 2
    print('| ' + ' | '.join([''] + names) + ' |')
    print('|' + '---|' * (len(names) + 1))
    for label, values in rows:
        print(f'| {label} | ' + ' | '.join(values) + ' |')
    del width


if __name__ == '__main__':
    main()
