#!/usr/bin/env python3
"""Print at actual size. Black square 80 mm, white quiet margin 16 mm."""
import argparse
from pathlib import Path
import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Rectangle
p=argparse.ArgumentParser();p.add_argument('--output',default='docs/markers');p.add_argument('--size-m',type=float,default=.08)
p.add_argument('--drone-ids',type=int,nargs='+',default=[0,1,2,3]);p.add_argument('--floor-ids',type=int,nargs='*',default=[10,11,12,13]);a=p.parse_args()
if set(a.drone_ids)&set(a.floor_ids) or not all(0<=i<50 for i in a.drone_ids+a.floor_ids):raise SystemExit('IDs must be distinct and in 0..49')
if not .02 <= a.size_m <= .15:raise SystemExit('marker size must be 0.02 to 0.15 m')
out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
with PdfPages(out/'markers.pdf',metadata={'Title':'Arena ArUco marker sheets','Author':'Flight test team','Subject':'Print at 100 percent; measure before mounting'}) as pdf:
    for mid in a.drone_ids+a.floor_ids:
        drone=mid in a.drone_ids
        marker=(cv2.aruco.generateImageMarker(dictionary,mid,800) if hasattr(cv2.aruco,'generateImageMarker') else cv2.aruco.drawMarker(dictionary,mid,800))
        # PNG includes the white margin; the PDF fixes the physical dimensions.
        cv2.imwrite(str(out/f'id_{mid}.png'),cv2.copyMakeBorder(marker,160,160,160,160,cv2.BORDER_CONSTANT,value=255))
        fig=plt.figure(figsize=(210/25.4,297/25.4));side=a.size_m*1000
        ax=fig.add_axes([0,0,1,1]);ax.set_xlim(0,210);ax.set_ylim(0,297);ax.axis('off')
        label=f'Drone d{a.drone_ids.index(mid)+1}' if drone else 'Floor reference'
        ax.text(105,270,f'{label} | ID {mid}',ha='center',fontsize=20,weight='bold')
        ax.text(105,257,'DICT_4X4_50',ha='center',fontsize=13)
        ax.text(105,244,f'Black square: {side:g} mm | White margin: {side*.2:g} mm',ha='center',fontsize=11)
        ax.text(105,230,'Print at 100% / actual size. Disable fit-to-page.',ha='center',fontsize=11)
        x,y=(210-side)/2,132-side/2
        ax.imshow(marker,cmap='gray',vmin=0,vmax=255,interpolation='nearest',extent=(x,x+side,y,y+side),origin='upper')
        margin=.2*side
        ax.add_patch(Rectangle((x-margin,y-margin),side+2*margin,side+2*margin,fill=False,edgecolor='.65',linestyle='--',linewidth=.6))
        ax.text(105,y+side+margin+10,'TOP / NOSE' if drone else 'FLOOR',ha='center',fontsize=11)
        ax.text(105,48,'Cut on the dashed line; retain the entire white margin.',ha='center',fontsize=10)
        ax.text(105,39,'Mount flat on matte backing. Measure the black side after printing.',ha='center',fontsize=10)
        if drone:ax.text(105,30,'Keep TOP toward the nose; configured yaw offset is +90 degrees.',ha='center',fontsize=10)
        ax.plot([65,145],[18,18],color='black');ax.plot([65,65],[16,20],color='black');ax.plot([145,145],[16,20],color='black')
        ax.text(105,10,'80 mm scale check',ha='center',fontsize=9)
        pdf.savefig(fig);plt.close(fig)
    # Append the supplied layout illustration without changing marker sheet scale.
    layout=Path(__file__).resolve().parents[1]/'docs/markers/arena-layout.png'
    if layout.exists():
        fig=plt.figure(figsize=(297/25.4,210/25.4))
        ax=fig.add_axes([.02,.02,.96,.96]);ax.axis('off')
        ax.imshow(plt.imread(layout));pdf.savefig(fig);plt.close(fig)
print(out/'markers.pdf')
