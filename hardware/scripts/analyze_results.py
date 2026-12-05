#!/usr/bin/env python3
"""Produce evidence tables, graphs and a <=10-page PDF from actual recorded runs.

No generated sample is labelled a hardware result. Localization accuracy needs
independent_reference.csv; estimate-versus-target is tracking error only.
"""
import argparse
import bisect
import csv
import json
import math
from collections import defaultdict
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages


def number(row,key):
    try:
        v=float(row.get(key,''));return v if math.isfinite(v) else None
    except (ValueError,TypeError):return None


def load_run(folder):
    rows=list(csv.DictReader((folder/'samples.csv').open()))
    if not rows:raise ValueError(f'{folder}: no samples')
    sources={r['source'] for r in rows}
    if len(sources)!=1:raise ValueError('simulation and hardware rows must be in distinct runs')
    return {'folder':folder,'name':folder.name,'source':next(iter(sources)),'rows':rows}


def metrics(run):
    groups=defaultdict(list)
    for r in run['rows']:
        if r['phase'] in ('','idle','landed'):continue
        if number(r,'ref_x') is None:continue
        groups[(r.get('attempt_id','1'),r['mission'],r['phase'],r['drone_id'])].append(r)
    out=[]
    for (attempt,mission,phase,drone),rows in groups.items():
        valid=[r for r in rows if r.get('valid')=='1' and number(r,'err_3d') is not None]
        item=dict(run=run['name'],source=run['source'],attempt=attempt,mission=mission,phase=phase,drone=drone,
                  samples=len(rows),valid_fraction=len(valid)/len(rows))
        if valid:
            errors=np.array([[number(r,'err_'+k) for k in 'xyz'] for r in valid],dtype=float)
            norm=np.linalg.norm(errors,axis=1)
            item.update(rmse_3d_m=float(np.sqrt(np.mean(norm**2))),p95_3d_m=float(np.quantile(norm,.95)),max_3d_m=float(norm.max()),
                        max_axis_error_m=float(np.abs(errors).max()),within_10cm_each_axis_fraction=float(np.mean(np.max(np.abs(errors),axis=1)<=.10)))
        out.append(item)
    return out


def time_groups(run):
    groups=defaultdict(list)
    for r in run['rows']:
        if r.get('valid')=='1' and number(r,'err_3d') is not None:groups[r['time']].append(r)
    return groups


def formation_sync(run):
    out=[]
    for stamp,rows in time_groups(run).items():
        if len(rows)<4 or len({r['drone_id'] for r in rows})!=4:continue
        actual=np.array([[number(r,'est_'+k) for k in 'xyz'] for r in rows])
        ref=np.array([[number(r,'ref_'+k) for k in 'xyz'] for r in rows])
        pairs=[(i,j) for i in range(len(rows)) for j in range(i+1,len(rows))]
        separation=min(np.linalg.norm(actual[i]-actual[j]) for i,j in pairs)
        shape=np.sqrt(np.mean([(np.linalg.norm(actual[i]-actual[j])-np.linalg.norm(ref[i]-ref[j]))**2 for i,j in pairs]))
        lags=[]
        for r in rows:
            v=np.array([number(r,'ref_v'+k) for k in 'xyz']);e=np.array([number(r,'err_'+k) for k in 'xyz'])
            if np.dot(v,v)>.05**2:lags.append(float(-np.dot(e,v)/np.dot(v,v)))
        out.append({'time':float(stamp),'t_rel':number(rows[0],'t_rel'),'separation_m':float(separation),
                    'formation_error_m':float(shape),'sync_spread_s':float(np.std(lags)) if len(lags)==4 else None})
    return out


def localization_validation(run):
    path=run['folder']/'independent_reference.csv'
    if not path.exists():return {'status':'NOT MEASURED: no independent reference'}
    indexed=defaultdict(list)
    for r in run['rows']:
        if r.get('valid')=='1' and number(r,'est_x') is not None:indexed[r['drone_id']].append(r)
    for rows in indexed.values():rows.sort(key=lambda r:float(r['time']))
    errors=[]
    for gt in csv.DictReader(path.open()):
        rows=indexed[gt['drone_id']]
        if not rows:continue
        t=float(gt['time']);times=[float(r['time']) for r in rows];i=bisect.bisect_left(times,t)
        choices=rows[max(0,i-1):i+1]
        r=min(choices,key=lambda r:abs(float(r['time'])-t))
        if abs(float(r['time'])-t)>.05:continue
        e=[float(r['est_'+k])-float(gt[k]) for k in 'xyz']
        errors.append(e)
    if not errors:return {'status':'NOT MEASURED: no reference matches within 50 ms'}
    e=np.array(errors);n=np.linalg.norm(e,axis=1)
    return {'status':'measured against supplied independent reference','samples':len(e),
            'rmse_3d_m':float(np.sqrt(np.mean(n*n))),'max_3d_m':float(n.max()),'mean_bias_xyz_m':e.mean(axis=0).tolist()}


def drift_validation(run):
    path=run['folder']/'disturbances.csv'
    if not path.exists():return [{'status':'NOT MEASURED: no documented disturbance events'}]
    out=[]
    for event in csv.DictReader(path.open()):
        t0=float(event['time']);drone=event['drone_id']
        rows=[r for r in run['rows'] if r['drone_id']==drone and t0-2<=float(r['time'])<=t0+20]
        start=None;last=None;settled=None
        for r in rows:
            t=float(r['time']);err=number(r,'err_3d')
            if t<t0:continue
            if r.get('valid')!='1' or err is None or err>.10 or (last is not None and t-last>.15):start=None
            elif start is None:start=t
            if start is not None and t-start>=1.:settled=start-t0;break
            last=t
        out.append({'drone':drone,'time':t0,'description':event.get('description',''),
                    'settling_time_s':settled,'status':'estimated tracking error <=10 cm for 1 s' if settled is not None else 'NOT OBSERVED in 20 s'})
    return out


def text_page(pdf,title,lines):
    import textwrap
    fig=plt.figure(figsize=(8.27,11.69));fig.text(.07,.95,title,fontsize=17,weight='bold',va='top')
    lines=[part for line in lines for part in textwrap.wrap(str(line),96) or ['']]
    fig.text(.07,.90,'\n'.join(lines[:57]),fontsize=9,va='top',linespacing=1.4)
    pdf.savefig(fig);plt.close(fig)


def main():
    p=argparse.ArgumentParser();p.add_argument('runs',nargs='+');p.add_argument('--output',required=True);a=p.parse_args()
    runs=[load_run(Path(x)) for x in a.runs];out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    table=[m for run in runs for m in metrics(run)]
    fields=list(dict.fromkeys(k for row in table for k in row))
    if fields:
        with (out/'metrics.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(table)
    evidence={run['name']:{'source':run['source'],'localization':localization_validation(run),
                          'drift_correction':drift_validation(run),'formation_sync':formation_sync(run)} for run in runs}
    (out/'evidence.json').write_text(json.dumps(evidence,indent=2,allow_nan=False))
    with PdfPages(out/'performance_report.pdf') as pdf:
        text_page(pdf,'Airlink performance and testing report',[
            'Generated from recorded samples; no unperformed hardware test is asserted.',
            *[f'{r["name"]}: {r["source"]}, {len(r["rows"])} samples' for r in runs], '',
            'Tracking error compares camera-estimated position with the commanded reference.',
            'Localization accuracy is reported only against independent_reference.csv (surveyed ground truth or independent measurement, same time/frame).',
            'Formation error is pair-distance shape error. Separation plots are centre-to-centre, not propeller clearance.',
            'Synchronization is a local time-lag proxy: -dot(position error, reference velocity)/speed squared. It excludes speeds <=0.05 m/s and requires all four valid drones.',
            'Browser timing is a conservative ticket-to-publication bound. Camera/driver buffering before a decoded browser frame requires separate measurement.',
            'Video has a nominal 20 fps container timebase; camera_frames.csv is authoritative for gaps and capture timing.',
            '10 cm statistics use each coordinate axis. Invalid samples reduce coverage; they never count as successful tracking.',
            'Hardware calibration and gains must be validated in the arena. No independent reference means localization accuracy is not measured.'])
        text_page(pdf,'Tracking results and data coverage',[
            'Full per-attempt, mission, phase and drone table: metrics.csv',
            *[f'{m["run"]} {m["mission"]}/{m["phase"]}/{m["drone"]}: valid {m["valid_fraction"]:.1%}; RMS {m.get("rmse_3d_m",float("nan")):.3f} m; max {m.get("max_3d_m",float("nan")):.3f} m' for m in table[:30]],
            'Additional rows remain in metrics.csv. Simulation results and hardware results retain separate source labels.'])
        for kind,title in [('trajectory','XY trajectories'),('error','Position tracking error'),('separation','Measured inter-drone separation'),('formation','Formation shape error'),('sync','Synchronization lag spread')]:
            fig,ax=plt.subplots(figsize=(10,6))
            for run in runs:
                if kind in ('trajectory','error'):
                    for drone in sorted({r['drone_id'] for r in run['rows']}):
                        rows=[r for r in run['rows'] if r['drone_id']==drone and r.get('valid')=='1' and number(r,'err_3d') is not None]
                        if not rows:continue
                        if kind=='trajectory':
                            ax.plot([number(r,'est_x') for r in rows],[number(r,'est_y') for r in rows],label=run['name']+'/'+drone)
                            ax.plot([number(r,'ref_x') for r in rows],[number(r,'ref_y') for r in rows],'--',alpha=.4)
                        else:ax.plot([number(r,'t_rel') for r in rows],[number(r,'err_3d') for r in rows],label=run['name']+'/'+drone)
                else:
                    key={'separation':'separation_m','formation':'formation_error_m','sync':'sync_spread_s'}[kind]
                    rows=[r for r in evidence[run['name']]['formation_sync'] if r[key] is not None]
                    ax.plot([r['t_rel'] for r in rows],[r[key] for r in rows],label=run['name'])
            if kind=='separation':ax.axhline(.15,color='red',ls='--',label='PS 0.15 m reference (verify clearance convention)')
            ax.set_title(title);ax.set_xlabel('X [m]' if kind=='trajectory' else 'Run time [s]')
            ax.set_ylabel('Y [m]' if kind=='trajectory' else 'Lag spread [s]' if kind=='sync' else 'Metres')
            if ax.lines:ax.legend(fontsize=6)
            ax.grid(alpha=.2);fig.tight_layout();fig.savefig(out/(kind+'.png'),dpi=150);pdf.savefig(fig);plt.close(fig)
        text_page(pdf,'Localization and drift correction evidence',[
            *[f'{name}: localization {json.dumps(data["localization"])}; drift correction {json.dumps(data["drift_correction"])}' for name,data in evidence.items()],
            'Use hold/hover segments for documented drift disturbances. Do not infer localization accuracy from estimate-versus-target error.',
            'Before/after changes in controller tuning should be separate attempts with unchanged calibration and matched trajectories.'])
        observations=[]
        for run in runs:
            obs=run['folder']/'observations.json'
            observations += [run['name']+': '+(obs.read_text() if obs.exists() else 'NOT RECORDED: complete observations.json during the session')]
        text_page(pdf,'Limitations, challenges and test observations',observations+[
            'Inspect topics.jsonl for frame age, tracking validity, telemetry freshness, safety transitions and landing requests.',
            'Report camera occlusions, lighting, Wi-Fi delays, saturation, calibration uncertainty, firmware mismatches and incomplete tests honestly.',
            'No hardware readiness conclusion follows from a successful software build or point-mass simulation.'])
    (out/'README.md').write_text('# Generated evidence\n\nperformance_report.pdf: nine pages maximum for this generator.\nmetrics.csv: per-attempt/mission/phase/drone metrics.\nevidence.json: formation, synchronization, independent localization and drift evidence.\nPNG files are reusable report figures.\nNo hardware success is inferred automatically.\n')
    print(out/'performance_report.pdf')


if __name__=='__main__':main()
