"""Integration benchmark rebuilt from the supplied README.

The original phase-8 run_offline.py was not attached. These explicit sinusoidal
fixtures provide the API used by the supplied verifier. They do not reproduce
an unavailable upstream data set or establish Gazebo/physical flight accuracy.
"""
import argparse
import copy
import json
from pathlib import Path
import time
import numpy as np
import yaml
from .config import DEFAULT_CONFIG_PATH,LocalizationConfig
from .pipeline import LocalizationPipeline


def compute_line_wave_state(t,num_drones=4,amplitude=.18,frequency=.18):
    n=int(num_drones);omega=2*np.pi*frequency
    phase=omega*float(t)-2*np.pi*np.arange(n)/n
    p=np.column_stack((np.linspace(.4,2.6,n),1.5+amplitude*np.sin(phase),np.ones(n)))
    v=np.zeros((n,3));a=np.zeros((n,3))
    v[:,1]=amplitude*omega*np.cos(phase);a[:,1]=-amplitude*omega**2*np.sin(phase)
    return p,v,a


def compute_circular_wave_state(t,num_drones=4,radius=.90,amplitude=.22,frequency=.18):
    n=int(num_drones);theta=2*np.pi*np.arange(n)/n;omega=2*np.pi*frequency
    phase=omega*float(t)-theta
    p=np.column_stack((1.5+radius*np.cos(theta),1.5+radius*np.sin(theta),1.2+amplitude*np.sin(phase)))
    v=np.zeros((n,3));a=np.zeros((n,3))
    v[:,2]=amplitude*omega*np.cos(phase);a[:,2]=-amplitude*omega**2*np.sin(phase)
    return p,v,a


def build_scaled_config(num_drones=4,task='circular',seed=42,pos_noise_std_xy=.015,pos_noise_std_z=.035):
    raw=copy.deepcopy(yaml.safe_load(DEFAULT_CONFIG_PATH.read_text()))
    raw['num_drones']=int(num_drones)
    trajectory=compute_line_wave_state if task=='line' else compute_circular_wave_state
    starts=trajectory(0.,num_drones)[0];starts[:,2]=0.
    raw['start_positions']=starts.tolist()
    raw['simulation'].update(seed=int(seed),pos_noise_std_xy=float(pos_noise_std_xy),pos_noise_std_z=float(pos_noise_std_z))
    return LocalizationConfig.from_dict(raw)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--task',choices=['line','circular'],default='circular')
    p.add_argument('--num-drones',type=int,default=4)
    p.add_argument('--duration',type=float,default=10.)
    args=p.parse_args()
    cfg=build_scaled_config(args.num_drones,args.task,pos_noise_std_xy=.01,pos_noise_std_z=.01)
    pipe=LocalizationPipeline(cfg);pipe.lock_ids(cfg.start_positions,0.)
    trajectory=compute_line_wave_state if args.task=='line' else compute_circular_wave_state
    pos,vel,_=trajectory(0.,args.num_drones)
    pipe.reset(position=pos,capture_ts=0.);pipe.tracker.X[:,3:]=vel
    rng=np.random.default_rng(42);errors=[];times=[];mismatches=0
    for frame in range(1,max(2,int(args.duration*30))+1):
        t=frame/30.;gt,_,acc=trajectory(t,args.num_drones)
        observed=gt+rng.normal(0.,.01,gt.shape)
        start=time.perf_counter()
        states=pipe.process_frame(observed[rng.permutation(args.num_drones)],t,t+.01,control_accel=acc)
        times.append((time.perf_counter()-start)*1000)
        est=np.array([s.position for s in states.values()])
        errors.extend(np.sum((est-gt)**2,axis=1))
        nearest=np.linalg.norm(est[:,None]-gt[None,:],axis=2).argmin(axis=1)
        mismatches+=int(np.sum(nearest!=np.arange(args.num_drones)))
    print(json.dumps({'fixture':'rebuilt README sinusoids; 1cm Gaussian noise; true acceleration feedforward',
          'task':args.task,'drones':args.num_drones,'rmse_m':float(np.sqrt(np.mean(errors))),
          'nearest_truth_identity_mismatches':mismatches,'mean_backend_ms':float(np.mean(times[5:])),
          'p99_backend_ms':float(np.percentile(times[5:],99))},indent=2))


if __name__=='__main__':main()
