#!/usr/bin/env python3
"""Predicted mission for another swarm size, built from one measured hardware run ( a prediction, not a flight ).

    python scripts/project_mission.py <run folder>  [--out DIR] [--drones 2 4] [--mission line|circle]
                                      [--hold 20] [--radius-many 0.43] [--box-many 1.25,0.75] [--seed 7]

  line    take-off, stabilize, formation, then the line held for --hold s ( default: mission.line_wave_sec )
  circle  take-off, stabilize, formation, then one full turn of the ring
  The mission defaults to the run's own ( circle if it reached 'circle_wave', else mission.initial_mission ).

What it does
  The swarm's own mission code ( core.staged_reference ) gives the reference for the whole mission. The
  tracking error that the drones actually had in the measured run ( est - ref, position and velocity ) is
  replayed on that reference:
    take-off       the measured take-off error, time-aligned ( it is a systematic climb lag, not noise )
    stabilize,
    formation      block bootstrap ( 2 s blocks, 0.75 s cross-fade ) of the measured hover error
    line hold      block bootstrap of the measured line error ( or of the hover error if the run never got there )
    circle         block bootstrap of the measured circle error in the ring's radial / tangential frame,
                   so the error turns with the ring
    landing        the measured onboard-landing motion ( no XY hold ), from the landing start
  For as many drones as the run had, the measured part is kept as it is and only the rest is projected.
  For more drones, every drone is projected; extra drones reuse a measured drone's error with the XY part
  rotated by a random angle only with --rotate-extra ( the measured drift shares one direction ). No safety intervention is simulated: the boundary and separation numbers in
  summary.csv say where the real safety would have stepped in.

Writes <out>/<n>_drones/: samples_predicted.csv ( 'source' = hardware | projected ), plots/*.png,
plots/summary.csv, and <out>/compare_separation.png.
Needs numpy, pandas, matplotlib, PyYAML, scipy ( ring planning for 3 drones ).
"""
import argparse, importlib, math, os, sys

import numpy as np
import pandas as pd
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt   # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'drona_swarm'))

DT = 0.05
# categorical order, validated for colour-vision deficiency ( drones and drone pairs )
SERIES = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17']
PHASE_COLOURS = {'takeoff': '#dde6f5', 'stabilize': '#e3f1df', 'formation': '#f6ecd9',
                 'circle_wave': '#efe0f2', 'line_wave': '#efe0f2', 'landing': '#f6d6d6', 'emergency_landing': '#f6d6d6'}
TEXT2 = '#555555'
CH = ['ex', 'ey', 'ez', 'evx', 'evy', 'evz']


def load_core(n, stagger, mirror=False):
    os.environ['DRONA_NUM_DRONES'] = str(n)
    os.environ['DRONA_MIRROR_X'] = '1' if mirror else '0'
    os.environ['DRONA_TRANSFER_STAGGER'] = str(stagger)
    from drona_swarm import core
    return importlib.reload(core)


# ---------------------------------------------------------------- measured run

def read_run(run):
    s = pd.read_csv(os.path.join(run, 'samples.csv'))
    ev = pd.read_csv(os.path.join(run, 'events.csv'))
    cfg = yaml.safe_load(open(os.path.join(run, 'hardware.yaml')))

    def first(cat, val):
        x = ev[(ev.category == cat) & (ev.value == val)]
        return float(x.t_rel.min()) if len(x) else None
    t = dict(mission=first('mission_phase', 'takeoff'), take=first('bridge_state', 'TAKEOFF'),
             flight=first('bridge_state', 'FLIGHT'), land=first('bridge_state', 'LANDING'),
             landed=first('bridge_state', 'LANDED'))
    if None in (t['mission'], t['take'], t['land']):
        sys.exit('The run needs a take-off and a landing')
    drones = sorted(s.drone_id.dropna().unique())
    by = {}
    for d in drones:
        x = s[s.drone_id == d].sort_values('t_rel').reset_index(drop=True)
        for k in ('est_x', 'est_y', 'est_z', 'est_vx', 'est_vy', 'est_vz'):
            x[k] = x[k].interpolate(limit_area='inside')
        by[d] = x
    return s, cfg, t, drones, by


def errors(x):
    e = np.stack([x.est_x - x.ref_x, x.est_y - x.ref_y, x.est_z - x.ref_z,
                  x.est_vx - x.ref_vx, x.est_vy - x.ref_vy, x.est_vz - x.ref_vz], axis=1)
    return e


def to_polar(e, refx, refy):
    """World XY error -> ( radial, tangential ) about the ring centre; columns 0,1 and 3,4."""
    phi = np.arctan2(refy, refx)
    c, s = np.cos(phi), np.sin(phi)
    out = e.copy()
    for a, b in ((0, 1), (3, 4)):
        out[:, a] = c*e[:, a] + s*e[:, b]
        out[:, b] = -s*e[:, a] + c*e[:, b]
    return out


def from_polar(e, refx, refy):
    phi = np.arctan2(refy, refx)
    c, s = np.cos(phi), np.sin(phi)
    out = e.copy()
    for a, b in ((0, 1), (3, 4)):
        out[:, a] = c*e[:, a] - s*e[:, b]
        out[:, b] = s*e[:, a] + c*e[:, b]
    return out


def rotate_xy(e, ang):
    c, s = math.cos(ang), math.sin(ang)
    out = e.copy()
    for a, b in ((0, 1), (3, 4)):
        out[:, a] = c*e[:, a] - s*e[:, b]
        out[:, b] = s*e[:, a] + c*e[:, b]
    return out


def bootstrap(pool, n_out, rng, start=None, block=40, fade=15):
    """Block bootstrap with a linear cross-fade; 'start' ( one row ) is faded out at the beginning."""
    cands = [(k, i) for k, seg in enumerate(pool) for i in range(0, len(seg) - block - fade + 1)]
    if not cands:
        raise ValueError('measured segment too short for the bootstrap')
    out = np.zeros((n_out + block + fade, pool[0].shape[1]))
    tail = None if start is None else np.repeat(start[None, :], fade, axis=0)
    pos = 0
    w = np.linspace(0, 1, fade)[:, None]
    while pos < n_out:
        k, i = cands[rng.integers(len(cands))]
        chunk = pool[k][i:i + block + fade].copy()
        if tail is not None:
            chunk[:fade] = (1 - w)*tail + w*chunk[:fade]
        out[pos:pos + block] = chunk[:block]
        tail = pool[k][i + block:i + block + fade]
        pos += block
    return out[:n_out]


# ---------------------------------------------------------------- one scenario

def scenario(n, run_data, args, rng):
    s, cfg, T, meas_drones, by = run_data
    m = cfg['mission']
    stagger = float(m.get('transfer_stagger_m', 0.0))
    core = load_core(n, stagger, bool(m.get('mirror_x', False)))
    kind = args.mission or ('circle' if (s.phase == 'circle_wave').any() else str(m.get('initial_mission', 'line')))
    main_phase = 'circle_wave' if kind == 'circle' else 'line_wave'
    measured = n == len(meas_drones)
    radius = float(m['circle_radius']) if measured else args.radius_many
    ids = list(core.IDS)
    off_take = T['take'] - T['mission']                    # take-off command after the mission start
    off_flight = (T['flight'] or T['take'] + 5.0) - T['take']

    if measured:
        init = []
        for d in ids:
            r0 = by[d][by[d].phase == 'takeoff'].iloc[0]
            init.append((r0.ref_x, r0.ref_y, r0.ref_z))
    else:
        init = list(core.line_layout(n, spacing_scale=float(m['spacing_scale']), altitude=-0.05))

    shape = dict(altitude=float(m['altitude']), spacing_scale=float(m['spacing_scale']), radius=radius,
                 wave_amplitude=float(m['wave_amplitude']), wave_period=float(m['wave_period']))
    omega = 0.20
    t_main = 6.0 + 3.0 + 6.0
    if kind == 'circle':
        t_end = t_main + 2.0 + 2*math.pi/omega                # orbit angle reaches 2 pi
    else:
        t_end = t_main + (args.hold if args.hold is not None else float(m.get('line_wave_sec', 20.0)))
    tau = np.arange(0.0, t_end + 1e-9, DT)
    refs = [core.staged_reference(kind, t, init, **shape) for t in tau]
    phase = np.array([r[2] for r in refs])
    rp = np.array([[p for p in r[0]] for r in refs])          # (T, n, 3)
    rv = np.array([[v for v in r[1]] for r in refs])

    # measured error pools ( from every measured drone )
    pools = {'hover': [], 'main': []}
    take_src, land_src = {}, {}
    for d in meas_drones:
        x = by[d]
        hv = x[x.phase.isin(['stabilize', 'formation'])]
        pools['hover'].append(errors(hv))
        c = x[(x.phase == main_phase) & x.ref_x.notna()]
        if len(c) >= 60:
            pools['main'].append(to_polar(errors(c), c.ref_x.values, c.ref_y.values) if kind == 'circle' else errors(c))
        take_src[d] = errors(x[x.phase == 'takeoff'])
        l = x[(x.t_rel >= T['land'])]
        l = l[l.t_rel <= (T['landed'] or l.t_rel.max())]
        z0 = l.iloc[0]
        cut = np.argmax((l.est_z.values <= 0.03)) or len(l)
        l = l.iloc[:cut + 1]
        land_src[d] = np.stack([l.est_x - z0.est_x, l.est_y - z0.est_y, l.est_z - z0.est_z,
                                l.est_vx, l.est_vy, l.est_vz], axis=1)

    if not pools['main']:
        if kind == 'circle':
            sys.exit('The run never reached the circle: no circle error to replay')
        pools['main'] = pools['hover']                   # the line was never held: replay the hover error
    polar = kind == 'circle'
    fwd = (lambda e, r: to_polar(e, r[:, 0], r[:, 1])) if polar else (lambda e, r: e)
    back = (lambda e, r: from_polar(e, r[:, 0], r[:, 1])) if polar else (lambda e, r: e)
    rows = []
    for i, d in enumerate(ids):
        src = meas_drones[i % len(meas_drones)]
        extra = i >= len(meas_drones) or not measured
        # every measured drone drifted toward -X: an extra drone keeps its source's error direction unless asked
        ang = rng.uniform(-math.pi, math.pi) if args.rotate_extra and extra and i >= len(meas_drones) else 0.0
        zscale = 1.0 if not extra or i < len(meas_drones) else rng.uniform(0.85, 1.15)
        E = np.zeros((len(tau), 6))
        source = np.array(['projected']*len(tau), dtype=object)

        # take-off: measured lag, time aligned
        ti = np.where(phase == 'takeoff')[0]
        tk = take_src[src]
        k = min(len(ti), len(tk))
        E[ti[:k]] = rotate_xy(tk[:k], ang)
        E[ti[:k], 2] *= zscale
        if extra and i >= len(meas_drones):
            E[ti[:k], 1] *= -1.0                        # extra drone: same -X climb drift, Y side flipped
            E[ti[:k], 4] *= -1.0
        E[ti[k:]] = E[ti[k - 1]] if k else 0
        # stabilize + formation
        hi = np.where(np.isin(phase, ['stabilize', 'formation']))[0]
        E[hi] = rotate_xy(bootstrap(pools['hover'], len(hi), rng, start=E[ti[-1]]), ang)
        # main phase ( circle: in the ring frame )
        ci = np.where(phase == main_phase)[0]
        startp = fwd(E[hi[-1]][None, :], rp[hi[-1]:hi[-1] + 1, i])[0]
        E[ci] = back(rotate_xy(bootstrap(pools['main'], len(ci), rng, start=startp), 0.0 if polar else ang), rp[ci, i])

        t_rel = T['mission'] + tau
        if measured:
            # keep everything the drone really flew ( up to the landing trigger )
            x = by[d]
            mx = x[(x.t_rel >= T['mission']) & (x.t_rel < T['land']) & x.ref_x.notna()]
            idx = np.clip(np.round((mx.t_rel.values - T['mission'])/DT).astype(int), 0, len(tau) - 1)
            E[idx] = errors(mx)
            source[idx] = 'hardware'
            last = idx.max()
            # projected circle after the trigger starts from the last measured error
            rest = np.arange(last + 1, len(tau))
            if len(rest):
                startp = fwd(E[last][None, :], rp[last:last + 1, i])[0]
                E[rest] = back(bootstrap(pools['main'], len(rest), rng, start=startp), rp[rest, i])

        est = rp[:, i, :] + E[:, :3]
        estv = rv[:, i, :] + E[:, 3:]
        for j in range(len(tau)):
            tt = tau[j] - off_take
            state = 'TAKEOFF' if tt < off_flight else 'FLIGHT'
            if tt < 0:
                state = 'ARMING'
            rows.append(dict(t_rel=t_rel[j], t=tt, drone_id=d, phase=phase[j], source=source[j], bridge_state=state,
                             ref_x=rp[j, i, 0], ref_y=rp[j, i, 1], ref_z=rp[j, i, 2],
                             ref_vx=rv[j, i, 0], ref_vy=rv[j, i, 1], ref_vz=rv[j, i, 2],
                             est_x=est[j, 0], est_y=est[j, 1], est_z=est[j, 2],
                             est_vx=estv[j, 0], est_vy=estv[j, 1], est_vz=estv[j, 2]))
        # landing: measured onboard-landing motion from the end position ( reference held 0.45 s, as logged )
        L = land_src[src]
        # the measured landings all slid toward -X: keep that direction, vary only the size for extra drones
        L = L.copy()
        if extra and i >= len(meas_drones):
            L[:, :2] *= rng.uniform(0.8, 1.2)
        p_end = est[-1]
        z_src = L[:, 2] - L[0, 2]                       # measured fall, scaled so this drone reaches the floor
        drop = -z_src[-1] if z_src[-1] < -0.05 else 1.0
        for j in range(1, len(L)):
            hold = j*DT <= 0.45
            rows.append(dict(t_rel=t_rel[-1] + j*DT, t=tau[-1] - off_take + j*DT, drone_id=d, phase='landing',
                             source='projected', bridge_state='LANDING',
                             ref_x=rp[-1, i, 0] if hold else np.nan, ref_y=rp[-1, i, 1] if hold else np.nan,
                             ref_z=rp[-1, i, 2] if hold else np.nan, ref_vx=np.nan, ref_vy=np.nan, ref_vz=np.nan,
                             est_x=p_end[0] + L[j, 0], est_y=p_end[1] + L[j, 1],
                             est_z=max(p_end[2]*(1 + z_src[j]/drop), 0.0),
                             est_vx=L[j, 3], est_vy=L[j, 4], est_vz=L[j, 5]*p_end[2]/drop))
    df = pd.DataFrame(rows)
    df = df[df.t >= -1.0].reset_index(drop=True)
    for k in 'xyz':
        df['err_' + k] = df['est_' + k] - df['ref_' + k]
    df['err_xy'] = np.hypot(df.err_x, df.err_y)
    df['err_3d'] = np.sqrt(df.err_x**2 + df.err_y**2 + df.err_z**2)
    if measured or not args.box_many:
        box = (float(cfg['positioning']['arena_x'][1]), float(cfg['positioning']['arena_y'][1]))
    else:
        box = tuple(float(v) for v in args.box_many.split(','))
    return df, dict(n=n, radius=radius, box=box, measured=measured, omega=omega, kind=kind, main_phase=main_phase,
                    n_meas=len(meas_drones),
                    t_hw_end=T['land'] - T['take'] if measured else None)


# ---------------------------------------------------------------- plots

def spans_of(df):
    d0 = df[df.drone_id == df.drone_id.iloc[0]]
    out, cur, a = [], None, None
    for t, p in zip(d0.t, d0.phase):
        if p != cur:
            if cur:
                out.append((cur, a, t))
            cur, a = p, t
    out.append((cur, a, d0.t.iloc[-1]))
    return out


def decorate(ax, spans, meta, labels=False):
    for p, a, b in spans:
        ax.axvspan(a, b, color=PHASE_COLOURS.get(p, '#f0f0f0'), lw=0, zorder=0)
        if labels:
            ax.text((a + b)/2, 1.01, p.replace('line_wave', 'line hold').replace('_wave', ''), transform=ax.get_xaxis_transform(),
                    ha='center', va='bottom', fontsize=7, color=TEXT2)
    if meta['measured'] and meta['t_hw_end'] is not None:
        ax.axvline(meta['t_hw_end'], color='#333333', lw=0.9, ls=':')
        if labels:
            ax.text(meta['t_hw_end'] + 0.3, 0.93, 'measured | projected  ', transform=ax.get_xaxis_transform(),
                    ha='right', va='top', fontsize=7, color='#333333')
    ax.grid(alpha=.3)


def note(fig, meta, run_name, top=False):
    if meta['measured'] and top:
        txt = (f'Measured ( {run_name} ) up to the landing trigger, then projected: the measured tracking error replayed '
               'on the rest of the circle, not flown.')
    elif meta['measured']:
        txt = (f'Left of the dotted line: measured ( {run_name} ).  Right of it: projected - the measured tracking error '
               'replayed on the rest of the mission, not flown.')
    else:
        geo = f' ( ring radius {meta["radius"]:.2f} m )' if meta['kind'] == 'circle' else ''
        txt = (f'Prediction: {meta["n"]}-drone {meta["kind"]} mission path{geo} with the tracking error measured on '
               f'hardware ( {run_name}, {meta["n_meas"]} drones ).')
    fig.text(0.01, 0.005, txt, fontsize=7, color=TEXT2, ha='left', va='bottom', wrap=True)


def seg_plot(ax, t, y, src, colour, lw=1.4, label=None, proj_label=None):
    """One line in one colour for the whole run; the dotted line on the time axis marks where the projection starts."""
    ax.plot(np.asarray(t), np.asarray(y), color=colour, lw=lw, label=label)


def make_plots(df, meta, out, run_name):
    os.makedirs(out, exist_ok=True)
    spans = spans_of(df)
    drones = sorted(df.drone_id.unique())
    col = {d: SERIES[i] for i, d in enumerate(drones)}
    tag = '' if meta['measured'] else f'{meta["n"]} drones, predicted - '
    files = []

    for d in drones:
        x = df[df.drone_id == d]
        for kind, pre, unit, mcol in (('position', '', 'm', '#1f5fbf'), ('velocity', 'v', 'm/s', '#c0392b')):
            fig, axes = plt.subplots(3, 1, figsize=(10, 7.4), sharex=True)
            for n_ax, (ax, k) in enumerate(zip(axes, 'xyz')):
                decorate(ax, spans, meta, labels=n_ax == 0)
                ax.plot(x.t, x['ref_' + pre + k], '--', color=TEXT2, lw=1.1, label='reference')
                seg_plot(ax, x.t, x['est_' + pre + k], x.source, mcol,
                         label='measured, then projected' if meta['measured'] else 'predicted')
                ax.set_ylabel(f'{pre}{k} [{unit}]')
            axes[0].legend(loc='lower right', fontsize=8)
            axes[0].set_title(f'{tag}{d}: {kind} vs reference', pad=14)
            axes[-1].set_xlabel('time from take-off [s]')
            note(fig, meta, run_name)
            fig.tight_layout(rect=(0, 0.03, 1, 1))
            name = f'{kind}_{d}.png'
            fig.savefig(os.path.join(out, name), dpi=130); plt.close(fig); files.append(name)

    fig, axes = plt.subplots(2, 1, figsize=(10, 6.2), sharex=True)
    for n_ax, (ax, k, lab) in enumerate(((axes[0], 'err_xy', 'horizontal error [m]'), (axes[1], 'err_z', 'vertical error [m]'))):
        decorate(ax, spans, meta, labels=n_ax == 0)
        for d in drones:
            x = df[df.drone_id == d]
            seg_plot(ax, x.t, x[k].abs(), x.source, col[d], lw=1.1, label=d)
        ax.set_ylabel(lab)
    axes[0].legend(fontsize=8, loc='upper left'); axes[0].set_title(f'{tag}Position error ( distance from the reference )', pad=14)
    axes[-1].set_xlabel('time from take-off [s]')
    note(fig, meta, run_name); fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(os.path.join(out, 'error.png'), dpi=130); plt.close(fig); files.append('error.png')

    fig, axes = plt.subplots(2, 1, figsize=(10, 6.2), sharex=True)
    lag = int(round(0.25/DT))
    for d in drones:
        x = df[df.drone_id == d].reset_index(drop=True)
        a = (x[['est_vx', 'est_vy', 'est_vz']].values[lag:] - x[['est_vx', 'est_vy', 'est_vz']].values[:-lag])/(lag*DT)
        t = x.t.values[lag:]; srcs = x.source.values[lag:]
        seg_plot(axes[0], t, np.hypot(a[:, 0], a[:, 1]), srcs, col[d], lw=1.0, label=d)
        seg_plot(axes[1], t, a[:, 2], srcs, col[d], lw=1.0, label=d)
    for n_ax, (ax, lab) in enumerate(((axes[0], 'horizontal accel [m/s²]'), (axes[1], 'vertical accel [m/s²]'))):
        decorate(ax, spans, meta, labels=n_ax == 0); ax.set_ylabel(lab)
    axes[0].legend(fontsize=8, loc='upper left')
    axes[0].set_title(f'{tag}Acceleration ( from velocity, 0.25 s difference )', pad=14)
    axes[-1].set_xlabel('time from take-off [s]')
    note(fig, meta, run_name); fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(os.path.join(out, 'acceleration.png'), dpi=130); plt.close(fig); files.append('acceleration.png')

    piv = {k: df.pivot_table(index='t', columns='drone_id', values='est_' + k) for k in 'xyz'}
    srcp = df.pivot_table(index='t', columns='drone_id', values='source', aggfunc='first')
    fig, ax = plt.subplots(figsize=(11.5, 4.2))
    decorate(ax, spans, meta, labels=True)
    closest = {}
    pairs = [(a, b) for i, a in enumerate(drones) for b in drones[i + 1:]]
    t_land = df[df.phase == 'landing'].t.min()
    for pi_, (a, b) in enumerate(pairs):
        dist = np.sqrt(sum((piv[k][a] - piv[k][b])**2 for k in 'xyz'))
        both_hw = np.where((srcp[a] == 'hardware') & (srcp[b] == 'hardware'), 'hardware', 'projected')
        seg_plot(ax, dist.index, dist.values, both_hw, SERIES[pi_ % len(SERIES)], lw=1.2, label=f'{a}-{b}')
        fly = dist[(dist.index >= 0) & (dist.index < t_land)]
        closest[f'{a}-{b}'] = (float(np.nanmin(fly.values)), float(fly.index[np.nanargmin(fly.values)]))
    ax.axhline(0.35, color='#c0392b', ls='--', lw=1, label='0.35 m swarm landing')
    ax.set_ylabel('separation [m]'); ax.set_xlabel('time from take-off [s]')
    ax.legend(fontsize=8, loc='upper left', bbox_to_anchor=(1.01, 1.0)); ax.set_title(f'{tag}Inter-drone separation', pad=14)
    note(fig, meta, run_name); fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(os.path.join(out, 'separation.png'), dpi=130); plt.close(fig); files.append('separation.png')

    fig, ax = plt.subplots(figsize=(7.4, 6.8))
    bx, by_ = meta['box']
    ax.add_patch(plt.Rectangle((-bx, -by_), 2*bx, 2*by_, fill=False, ec='#999999', lw=1, ls='-.'))
    ax.text(-bx, by_ + 0.02, f'safety box ±{bx:.2f} x ±{by_:.2f} m', fontsize=7, color=TEXT2)
    for d in drones:
        x = df[df.drone_id == d]
        ax.plot(x.ref_x, x.ref_y, '--', color=col[d], lw=1, alpha=.8)
        ax.plot(x.est_x, x.est_y, color=col[d], lw=1.2,
                label=f'{d} measured, then projected' if meta['measured'] else d)
        ax.plot(x.est_x.iloc[0], x.est_y.iloc[0], 'o', color=col[d])
        ax.plot(x.est_x.iloc[-1], x.est_y.iloc[-1], 'x', color=col[d], ms=8)
        ax.annotate(d, (x.est_x.iloc[0], x.est_y.iloc[0]), textcoords='offset points', xytext=(6, -12), fontsize=8)
    lim = max(bx, by_, float(df.est_x.abs().max()), float(df.est_y.abs().max())) + 0.15
    ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim)
    ax.set_aspect('equal'); ax.grid(alpha=.3); ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
    ax.set_title(f'{tag}Top view: {"full circle" if meta["kind"] == "circle" else "line"} '
                 '( o = start, x = touchdown, dashed = reference )', fontsize=10)
    ax.legend(fontsize=7, loc='upper right')
    note(fig, meta, run_name, top=True); fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(os.path.join(out, 'topview.png'), dpi=130); plt.close(fig); files.append('topview.png')

    # summary table ( also the table view of every chart )
    lines = []
    for d in drones:
        for src in ('hardware', 'projected'):
            for p in ['takeoff', 'stabilize', 'formation', meta['main_phase'], 'landing']:
                x = df[(df.drone_id == d) & (df.phase == p) & (df.source == src) & df.err_xy.notna()]
                if not len(x):
                    continue
                lines.append([d, src, p, len(x), f'{np.sqrt((x.err_xy**2).mean()):.3f}', f'{x.err_xy.max():.3f}',
                              f'{np.sqrt((x.err_z**2).mean()):.3f}', f'{x.err_z.abs().max():.3f}',
                              f'{np.hypot(x.est_vx, x.est_vy).mean():.3f}'])
    summ = pd.DataFrame(lines, columns=['drone', 'source', 'phase', 'samples', 'rms_err_xy_m', 'max_err_xy_m',
                                        'rms_err_z_m', 'max_err_z_m', 'mean_speed_mps'])
    fl = df[df.phase != 'landing']
    outside = {d: float(((fl[fl.drone_id == d].est_x.abs() > bx) | (fl[fl.drone_id == d].est_y.abs() > by_)).sum()*DT)
               for d in drones}
    with open(os.path.join(out, 'summary.csv'), 'w') as fh:
        summ.to_csv(fh, index=False)
        fh.write('\npair,closest_separation_in_flight_m,at_time_from_takeoff_s\n')
        for k, (v, t) in closest.items():
            fh.write(f'{k},{v:.3f},{t:.2f}\n')
        fh.write(f'\ndrone,seconds_outside_safety_box_in_flight ( box ±{bx} x ±{by_} m )\n')
        for d, v in outside.items():
            fh.write(f'{d},{v:.2f}\n')
    return summ, closest, outside


def flight_stats(df, box):
    fl = df[(df.phase != 'landing') & (df.t >= 0)]
    ds = sorted(fl.drone_id.unique())
    est = {k: fl.pivot_table(index='t', columns='drone_id', values='est_' + k) for k in 'xyz'}
    ref = {k: fl.pivot_table(index='t', columns='drone_id', values='ref_' + k) for k in 'xyz'}
    pairs = [(p, q) for i, p in enumerate(ds) for q in ds[i + 1:]]
    dmin = min(float(np.sqrt(sum((est[k][p] - est[k][q])**2 for k in 'xyz')).min()) for p, q in pairs)
    rmin = min(float(np.sqrt(sum((ref[k][p] - ref[k][q])**2 for k in 'xyz')).min()) for p, q in pairs)
    out = bool(((fl.est_x.abs() > box[0]) | (fl.est_y.abs() > box[1])).any())
    px, py = fl.est_x + 0.65*fl.est_vx, fl.est_y + 0.65*fl.est_vy      # safety's 0.65 s velocity prediction
    pred = bool(((px.abs() > box[0]) | (py.abs() > box[1])).any())
    return dmin, rmin, out, pred


def results_table(frames, trial_rows, run_data, out):
    """The measured run and every prediction side by side ( results_table.csv )."""
    _, _, T, meas_drones, by = run_data
    meta0 = next(iter(frames.values()))[1]
    mp = meta0['main_phase']

    def stats(df, phase):
        x = df[(df.phase == phase) & df.err_xy.notna()]
        if not len(x):
            return None
        return (np.sqrt((x.err_xy**2).mean()), x.err_xy.max(), np.sqrt((x.err_z**2).mean()))

    def fmt(st, k):
        return '-' if st is None else f'{st[k]:.3f}'

    def closest(df):
        fl = df[(df.phase != 'landing') & (df.t >= 0) & df.est_x.notna()]
        ds = sorted(fl.drone_id.unique())
        est = {k: fl.pivot_table(index='t', columns='drone_id', values='est_' + k) for k in 'xyz'}
        return min(float(np.sqrt(sum((est[k][p] - est[k][q])**2 for k in 'xyz')).min())
                   for i, p in enumerate(ds) for q in ds[i + 1:])
    # measured run ( flown ), up to its landing trigger
    hw = pd.concat([by[d].assign(drone_id=d) for d in meas_drones])
    hw = hw[(hw.t_rel >= T['take']) & (hw.t_rel < T['land']) & (hw.valid == 1)].copy()
    hw['t'] = (hw.t_rel - T['take']).round(2)
    for k in 'xyz':
        hw['err_' + k] = hw['est_' + k] - hw['ref_' + k]
    hw['err_xy'] = np.hypot(hw.err_x, hw.err_y)
    reached = hw[hw.phase == mp]
    cols = [f'{len(meas_drones)} drones, measured ( flown )']
    st_f, st_m = stats(hw, 'formation'), stats(hw, mp)
    data = [[fmt(st_f, 0), fmt(st_f, 1), fmt(st_m, 0), fmt(st_m, 1), fmt(st_m, 2), f'{closest(hw):.2f}', '-',
             f'no: landed {T["land"] - T["take"]:.1f} s after take-off' + ('' if len(reached) else f' ( before the {"line hold" if mp == "line_wave" else mp} )')]]
    trials = {r[0]: r for r in trial_rows}
    for n, (df, meta) in sorted(frames.items()):
        st_f, st_m = stats(df, 'formation'), stats(df, mp)
        tr = trials.get(n)
        dur = df[df.phase == mp].t
        cols.append(f'{n} drones, predicted' if not meta['measured'] else f'{n} drones, measured then projected')
        data.append([fmt(st_f, 0), fmt(st_f, 1), fmt(st_m, 0), fmt(st_m, 1), fmt(st_m, 2),
                     f'{float(tr[4]):.2f} ( worst 5 %: {float(tr[5]):.2f} )' if tr else f'{closest(df):.2f}',
                     f'{tr[6]} %' if tr else '-', f'if no safety landing: {dur.max() - dur.min():.0f} s of {"line hold" if mp == "line_wave" else mp}'])
    name = 'line hold' if mp == 'line_wave' else 'circle'
    metrics = ['formation: RMS horizontal error [m]', 'formation: max horizontal error [m]',
               f'{name}: RMS horizontal error [m]', f'{name}: max horizontal error [m]', f'{name}: RMS vertical error [m]',
               'closest inter-drone separation in flight [m]', 'runs closer than 0.35 m ( swarm lands )',
               'mission completed']
    table = pd.DataFrame(np.array(data, dtype=object).T, index=metrics, columns=cols)
    table.index.name = 'metric'
    table.to_csv(os.path.join(out, 'results_table.csv'))
    print(table.to_string())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--out', default=None)
    ap.add_argument('--drones', type=int, nargs='+', default=[2, 4])
    ap.add_argument('--mission', choices=['line', 'circle'], default=None)
    ap.add_argument('--hold', type=float, default=None, help='line: seconds the line is held ( default line_wave_sec )')
    ap.add_argument('--radius-many', type=float, default=0.43, help='ring radius when projecting to more drones')
    ap.add_argument('--box-many', default='', help='safety box half sizes x,y for other swarm sizes ( default: the run\'s )')
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--rotate-extra', action='store_true', help='rotate the XY error of drones beyond the measured count')
    ap.add_argument('--trials', type=int, default=200, help='repeat the projection to estimate how often a limit trips')
    a = ap.parse_args()
    run = a.run.rstrip('/')
    out = a.out or os.path.join(run, 'prediction')
    data = read_run(run)
    name = os.path.basename(run)[:len('hardware_20261202T125520')]
    compare = {}
    trial_rows = []
    frames = {}
    for n in a.drones:
        rng = np.random.default_rng(a.seed + n)
        df, meta = scenario(n, data, a, rng)
        folder = os.path.join(out, f'{n}_drones')
        os.makedirs(folder, exist_ok=True)
        df.to_csv(os.path.join(folder, 'samples_predicted.csv'), index=False)
        frames[n] = (df, meta)
        summ, closest, outside = make_plots(df, meta, os.path.join(folder, 'plots'), name)
        piv = {k: df.pivot_table(index='t', columns='drone_id', values='est_' + k) for k in 'xyz'}
        ds = sorted(df.drone_id.unique())
        dmin = np.min([np.sqrt(sum((piv[k][p] - piv[k][q])**2 for k in 'xyz'))
                       for i, p in enumerate(ds) for q in ds[i + 1:]], axis=0)
        compare[n] = (piv['x'].index.values, dmin, meta)
        c = summ[(summ.phase == meta['main_phase'])]
        geo = f'  ring radius {meta["radius"]:.2f} m' if meta['kind'] == 'circle' else ''
        print(f'{n} drones  {meta["kind"]}{geo}  box ±{meta["box"][0]} x ±{meta["box"][1]}')
        for _, r in c.iterrows():
            print(f'   {r.drone} {r.source:9s} {meta["kind"]} rms xy {r.rms_err_xy_m}  max {r.max_err_xy_m}  rms z {r.rms_err_z_m}')
        print('   closest separation ' + ', '.join(f'{k} {v:.2f} m' for k, (v, _) in closest.items()))
        print('   time outside the safety box ' + ', '.join(f'{d} {v:.1f} s' for d, v in outside.items()))
        res = [flight_stats(scenario(n, data, a, np.random.default_rng(1000*n + k))[0], meta['box']) for k in range(a.trials)]
        dm = np.array([r[0] for r in res]); ob = np.array([r[2] for r in res]); pb = np.array([r[3] for r in res])
        trial_rows.append([n, f'{meta["radius"]:.2f}', f'{res[0][1]:.3f}', a.trials, f'{np.median(dm):.3f}',
                           f'{np.percentile(dm, 5):.3f}', f'{(dm < 0.35).mean()*100:.1f}', f'{ob.mean()*100:.1f}',
                           f'{pb.mean()*100:.1f}'])
        print(f'   {a.trials} repeats: reference closest {res[0][1]:.2f} m, flown closest median {np.median(dm):.2f} m '
              f'( 5 % worst {np.percentile(dm, 5):.2f} m ), under 0.35 m in {(dm < 0.35).mean()*100:.0f} %, '
              f'outside the box in {ob.mean()*100:.0f} %, 0.65 s prediction outside in {pb.mean()*100:.0f} %')
    fig, ax = plt.subplots(figsize=(10, 4))
    for i, (n, (t, dmin, meta)) in enumerate(sorted(compare.items())):
        ax.plot(t, dmin, color=SERIES[i], lw=1.3, label=f'{n} drones' + (' ( measured, then projected )' if meta['measured'] else ', predicted'))
    ax.axhline(0.35, color='#c0392b', ls='--', lw=1, label='0.35 m swarm landing')
    ax.set_xlabel('time from take-off [s]'); ax.set_ylabel('closest pair [m]'); ax.grid(alpha=.3)
    kind = next(iter(compare.values()))[2]['kind']
    ax.set_title(f'Closest inter-drone separation, {kind} mission'); ax.legend(fontsize=8, loc='upper right')
    fig.text(0.01, 0.005, f'Prediction with the tracking error measured on hardware ( {name}, {len(data[3])} drones ).',
             fontsize=7, color=TEXT2)
    fig.tight_layout(rect=(0, 0.04, 1, 1)); fig.savefig(os.path.join(out, 'compare_separation.png'), dpi=130); plt.close(fig)
    results_table(frames, trial_rows, data, out)
    pd.DataFrame(trial_rows, columns=['drones', 'ring_radius_m', 'reference_closest_m', 'repeats', 'closest_median_m',
                                      'closest_5pct_worst_m', 'pct_runs_under_0p35m', 'pct_runs_outside_box',
                                      'pct_runs_prediction_outside_box']
                 ).to_csv(os.path.join(out, 'repeats_summary.csv'), index=False)
    print(f'Written to {out}')


if __name__ == '__main__':
    main()
