#!/usr/bin/env python3
"""ME696 v01: read-only collision feasibility screen, NOT an obstacle-aware equilibrium solver."""
import argparse, csv, json
from pathlib import Path
import math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

THICKNESS_MM=0.185

def segment_intersects_rect(x1,y1,x2,y2,l,r,b,t):
    """Closed segment vs axis-aligned rectangle, Liang-Barsky clipping."""
    dx=x2-x1; dy=y2-y1; p=[-dx,dx,-dy,dy]; q=[x1-l,r-x1,y1-b,t-y1]
    lo,hi=0.,1.
    for pi,qi in zip(p,q):
        if abs(pi)<1.e-13:
            if qi<0: return False
        else:
            u=qi/pi
            if pi<0: lo=max(lo,u)
            else: hi=min(hi,u)
            if lo>hi: return False
    return True

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--input',default='02_Modeling/results/v21_full_cycle_geometry.csv')
    ap.add_argument('--out',default='04_Obstacle_Traversal/results')
    ap.add_argument('--figures',default='04_Obstacle_Traversal/figures')
    ap.add_argument('--obstacle-left-mm',type=float,default=2.0)
    ap.add_argument('--obstacle-width-mm',type=float,default=0.35)
    ap.add_argument('--obstacle-height-mm',type=float,default=1.85)
    ap.add_argument('--thickness-mm',type=float,default=THICKNESS_MM)
    args=ap.parse_args()
    if args.obstacle_height_mm<10*args.thickness_mm-1e-9: ap.error('Rubric requires obstacle height >=10*thickness')
    if args.obstacle_width_mm<=0 or args.thickness_mm<=0: ap.error('width and thickness must be positive')
    out=Path(args.out);fig=Path(args.figures);out.mkdir(parents=True,exist_ok=True);fig.mkdir(parents=True,exist_ok=True)
    with open(args.input,newline='') as f: rows=list(csv.DictReader(f))
    if not rows: ap.error('Empty input')
    n=12; h=args.obstacle_height_mm; t=args.thickness_mm; a=args.obstacle_left_mm; b=a+args.obstacle_width_mm; radius=t/2
    data=[];states=[]
    for row in rows:
        xs=np.array([float(row[f'x{i}_mm']) for i in range(n+1)])
        zs=np.array([float(row[f'z{i}_mm']) for i in range(n+1)])
        contacts=sum(segment_intersects_rect(xs[i],zs[i],xs[i+1],zs[i+1],a-radius,b+radius,-radius,h+radius) for i in range(n))
        # x_front crossing is only a kinematic screen, and crossing x_front alone is not traversal
        data.append({'angle_deg':float(row['angle_deg']),'com_x_mm':float(row['com_x_mm']),
                     'highest_centerline_mm':float(zs.max()),'highest_top_surface_mm':float(zs.max()+radius),
                     'front_x_mm':float(xs.max()),'overlaps_obstacle':int(contacts>0),'intersected_segments':contacts})
        states.append((xs,zs))
    max_height=max(d['highest_centerline_mm'] for d in data)
    max_top=max(d['highest_top_surface_mm'] for d in data)
    collisions=sum(d['overlaps_obstacle'] for d in data)
    far_side=sum(d['front_x_mm']>b for d in data)
    # For flat-ground recorded shapes, all centerlines remain below the obstacle's top; cannot clear.
    admissible=[d for d in data if not d['overlaps_obstacle']]
    traversed=False
    summary={
      'analysis':'READ-ONLY flat-ground trajectory replay against obstacle. NOT coupled obstacle-contact simulation.',
      'rubric_height_mm':10*t,'obstacle_height_mm':h,'obstacle_left_mm':a,'obstacle_width_mm':args.obstacle_width_mm,
      'thickness_mm':t,'states':len(data),'max_centerline_height_mm':max_height,'max_top_surface_height_mm':max_top,
      'height_deficit_centerline_mm':max(0,h-max_height),'height_deficit_top_surface_mm':max(0,h-max_top),
      'states_intersecting_obstacle':collisions,'states_with_front_past_far_edge':far_side,
      'certified_traversal':traversed,'status':'NOT DEMONSTRATED',
      'reason':'The flat-ground equilibrium trajectories never attain the required obstacle top height; any geometric overlap indicates unmodeled obstacle contact. An obstacle-aware re-solve, support transfers, and collision-free crossing are required.'}
    with (out/'v01_obstacle_screen.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=data[0].keys());w.writeheader();w.writerows(data)
    (out/'v01_obstacle_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    f,axs=plt.subplots(2,1,figsize=(10,8),layout='constrained')
    for idx in [0,len(data)//4,len(data)//2,3*len(data)//4,len(data)-1]:
        xs,zs=states[idx];axs[0].plot(xs,zs,'-',lw=1.8,label=f'{data[idx]["angle_deg"]:.1f}°')
    axs[0].add_patch(plt.Rectangle((a,0),b-a,h,facecolor='#de8b67',alpha=.55,edgecolor='#a34829'))
    axs[0].axhline(h,color='#a34829',ls=':',label=f'obstacle h={h:.3f} mm')
    axs[0].set(xlabel='Global X [mm]',ylabel='Centerline Z [mm]',title='Flat-ground baseline states vs. proposed step obstacle')
    axs[0].set_aspect('equal',adjustable='datalim');axs[0].legend(fontsize=8,ncol=3)
    axs[1].plot([d['angle_deg'] for d in data],[d['highest_top_surface_mm'] for d in data],label='highest estimated strip top surface')
    axs[1].axhline(h,color='#a34829',ls='--',label='required obstacle top')
    axs[1].set(xlabel='Magnet angle [degrees]',ylabel='Height above floor [mm]',title=f'No baseline state reaches obstacle height; maximum top surface {max_top:.3f} mm')
    axs[1].legend()
    f.savefig(fig/'v01_obstacle_feasibility.png',dpi=170)
    plt.close(f)
    print('=== ME696 OBSTACLE TRAVERSAL — BASELINE FEASIBILITY SCREEN ===')
    print(f'Input states: {len(data)} | nominal thickness: {t:.3f} mm | required h>= {10*t:.3f} mm')
    print(f'Obstacle: x=[{a:.3f},{b:.3f}] mm, height={h:.3f} mm')
    print(f'Max centerline height: {max_height:.6f} mm')
    print(f'Max estimated top-surface height: {max_top:.6f} mm')
    print(f'Top-surface height shortfall: {max(0,h-max_top):.6f} mm')
    print(f'Baseline states intersecting obstacle (conservative thickness screen): {collisions}/{len(data)}')
    print('TRAVERSAL: NOT DEMONSTRATED — requires obstacle-aware equilibrium/contact solver.')
    print(f'SAVED: {out}/v01_obstacle_summary.json, {out}/v01_obstacle_screen.csv, {fig}/v01_obstacle_feasibility.png')

if __name__=='__main__': main()
