#!/usr/bin/env python3
"""Calibrate the browser's exact resolution from saved checkerboard JPEGs."""
import argparse
import glob
import json
from pathlib import Path
import cv2
import numpy as np
import yaml


def main():
    p=argparse.ArgumentParser();p.add_argument('--images',required=True);p.add_argument('--columns',type=int,default=9)
    p.add_argument('--rows',type=int,default=6);p.add_argument('--square-m',type=float,required=True)
    p.add_argument('--config',required=True);p.add_argument('--output',required=True);a=p.parse_args()
    obj=np.zeros((a.columns*a.rows,3),np.float32);obj[:,:2]=np.mgrid[:a.columns,:a.rows].T.reshape(-1,2)*a.square_m
    objects=[];pixels=[];size=None;used=[]
    for name in sorted(glob.glob(a.images)):
        img=cv2.imread(name,cv2.IMREAD_GRAYSCALE)
        if img is None:continue
        current=(img.shape[1],img.shape[0])
        if size is not None and size!=current:raise ValueError('calibration images have mixed resolutions')
        size=current;ok,corners=cv2.findChessboardCornersSB(img,(a.columns,a.rows))
        if ok:objects.append(obj);pixels.append(corners);used.append(name)
    if len(objects)<12:raise ValueError('need at least 12 sharp checkerboard views at varied angles/positions')
    rms,K,D,rv,tv=cv2.calibrateCamera(objects,pixels,size,None,None)
    cfg=yaml.safe_load(Path(a.config).read_text());pos=cfg['positioning']
    pos.update(camera_matrix=K.reshape(-1).tolist(),distortion=D.reshape(-1).tolist(),capture_width=size[0],capture_height=size[1],camera_resolution=list(size))
    cfg['readiness']['calibration_verified']=False
    cfg['readiness']['calibration_id']=Path(a.output).stem
    Path(a.output).write_text(yaml.safe_dump(cfg,sort_keys=False))
    Path(a.output+'.calibration.json').write_text(json.dumps({'rms_px':rms,'image_size':size,'images':used,'camera_matrix':K.tolist(),'distortion':D.tolist()},indent=2))
    print(f'Calibration RMS {rms:.3f} px. Validate held-out views and surveyed arena positions before confirming calibration.')


if __name__=='__main__':main()
