#!/usr/bin/env python3
"""Reproducible point-mass baseline using the team's planner/control/safety math.

This is not Gazebo or a hardware validation. Plant equations are from devo's
plant.py (first-order velocity servo, wind, bounded acceleration and noise).
The new hardware track filter is used with synthetic noisy positions, not images.
"""
import argparse
import csv
import json
import math
import random
import sys
import yaml
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/drona_swarm'))
from drona_swarm.core import IDS, line_layout, staged_reference, line_circle_reference, control_velocity_limited, slew_velocity, clamp_norm
from drona_swarm.safety_math import evaluate_safety
from drona_swarm.hardware_envelope import rectangular_problem


def pure(name):
    path=ROOT/'src/drona_swarm/drona_swarm'/name
    ns={};exec(compile(path.read_text().split('import rclpy')[0],str(path),'exec'),ns);return ns


def run(kind,folder,duration,cfg):
    rng=random.Random(104);vision=pure('positioning_adapter.py');Recorder=pure('flight_logger.py')['Recorder']
    tracks={d:vision['DroneTrack'](vision['TRACK_DEFAULTS']) for d in IDS}
    m=cfg['mission'];c=cfg['controller'];collision=cfg['collision'];positioning=cfg['positioning']
    p=dict(zip(IDS,line_layout(4,spacing_scale=m['spacing_scale'],altitude=0.)));v={d:(0.,0.,0.) for d in IDS};cmd={d:(0.,0.,0.) for d in IDS};initial=list(p.values())
    r=Recorder(folder,'simulation',IDS)
    gt=(folder/'independent_reference.csv').open('w',newline='');writer=csv.writer(gt);writer.writerow(['time','drone_id','x','y','z'])
    bounds=tuple(tuple(positioning['arena_'+axis]) for axis in 'xyz');dt=.02
    for k in range(int((duration+1)/dt)):
        t=k*dt;stamp=1000.+t
        if k%2==0:
            for d in IDS:
                z=tuple(x+rng.gauss(0,.005) for x in p[d]);tracks[d].measure(z,stamp)
        states={d:track.state(stamp,bounds) for d,track in tracks.items()}
        active=t>=1.
        shape={k:m[k] for k in ('altitude','spacing_scale','wave_amplitude','wave_period')}
        shape['radius']=m['circle_radius']
        if kind=='line_circle_wave':refs,vels,phase=line_circle_reference(max(0.,t-1),initial,line_wave_sec=m['line_wave_sec'],**shape)
        else:refs,vels,phase=staged_reference(kind,max(0.,t-1),initial,**shape)
        targets={d:{'p':q,'v':w} for d,q,w in zip(IDS,refs,vels)} if active else {}
        requested={d:slew_velocity(cmd[d],control_velocity_limited(targets[d]['p'],targets[d]['v'],states[d]['p'],states[d]['v'],
                   kp_xy=c['kp_xy'],kd_xy=c['kd_xy'],kp_z=c['kp_z'],kd_z=c['kd_z'],max_xy=c['max_xy_speed'],max_z=c['max_z_speed']),c['max_acceleration']*dt) for d in IDS} if active else cmd
        if active:
            mode,reason,cmd,sep,error=evaluate_safety(states,requested,targets,min_sep=collision['critical_distance'],
                prediction_separation=collision['warning_distance'],prediction_sec=collision['prediction_horizon'],xymax=m['xy_limit'],zmax=m['z_limit'])
            boundary=rectangular_problem(states,cmd,targets,(bounds[0][1],bounds[1][1]),collision['prediction_horizon'])
            if boundary:mode,cmd='HOLD',{d:(0.,0.,0.) for d in IDS}
        else:mode='WAITING'
        for i,d in enumerate(IDS):
            wind=(.11*math.sin(.65*t+i*.4),.07*math.cos(.41*t+i*.7),.04*math.sin(.52*t+i))
            acceleration=clamp_norm(tuple((cmd[d][j]-v[d][j])/.38+wind[j]+rng.gauss(0,.012) for j in range(3)),1.7)
            v[d]=clamp_norm(tuple(v[d][j]+acceleration[j]*dt for j in range(3)),1.2)
            p[d]=tuple(p[d][j]+v[d][j]*dt for j in range(3))
            if p[d][2]<0:p[d]=(p[d][0],p[d][1],0.);v[d]=(v[d][0],v[d][1],0.)
        if k%5==0:
            # states describe pre-integration time; truth must match that instant.
            r.sample(stamp,kind,phase if active else 'idle',targets,states,requested,cmd,mode,'SIMULATION',{})
            for d in IDS:writer.writerow([stamp,d,*(p[d][j]-v[d][j]*dt for j in range(3))])
    r.close();gt.close()
    (folder/'hardware.yaml').write_text(yaml.safe_dump(cfg,sort_keys=False))
    (folder/'observations.json').write_text(json.dumps({'model':'team first-order point-mass servo; not rotor dynamics or Gazebo',
        'localization':'synthetic Gaussian positions filtered by hardware DroneTrack; no image detection',
        'seed':104,'duration_s':duration,'disturbance':'continuous model wind; no manual disturbance event test',
        'hardware_tested':False},indent=2))


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',required=True);parser.add_argument('--seconds',type=float,default=40.)
    parser.add_argument('--config',default=str(ROOT/'config/hardware.yaml'))
    a=parser.parse_args();out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    cfg=yaml.safe_load(Path(a.config).read_text())
    for kind in ('line','circle','line_circle_wave'):
        folder=out/('simulation_'+kind)
        if folder.exists():raise ValueError(f'{folder} exists; choose a new output directory')
        folder.mkdir();run(kind,folder,a.seconds,cfg);print(folder)


if __name__=='__main__':main()
