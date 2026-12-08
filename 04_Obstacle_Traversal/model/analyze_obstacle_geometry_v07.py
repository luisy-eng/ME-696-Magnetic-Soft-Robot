#!/usr/bin/env python3
"""Plot and summarize obstacle-constrained strip pose histories.

Reads v07_node_geometry.csv; no physics solve, no contact force inference.
All distances in mm, and the circular thickness proxy is approximate.
"""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path

import numpy as np


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--geometry', required=True, type=Path)
    ap.add_argument('--out', required=True, type=Path)
    ap.add_argument('--figures', required=True, type=Path)
    ap.add_argument('--step-left-mm', type=float, default=2.0)
    ap.add_argument('--step-width-mm', type=float, default=.35)
    ap.add_argument('--step-height-mm', type=float, default=1.85)
    ap.add_argument('--thickness-mm', type=float, default=.185)
    ap.add_argument('--samples', type=int, default=9)
    a = ap.parse_args()
    if a.samples < 2 or a.step_width_mm <= 0 or a.step_height_mm <= 0:
        ap.error('Invalid samples or obstacle geometry')
    with a.geometry.open(newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        ap.error('Geometry CSV contains no data')
    groups = defaultdict(list)
    for r in rows:
        groups[float(r['angle_deg'])].append(r)
    angles = sorted(groups)
    states = []
    radius = a.thickness_mm/2
    far_edge = a.step_left_mm + a.step_width_mm
    for angle in angles:
        group = sorted(groups[angle], key=lambda r:int(r['node']))
        inds = [int(r['node']) for r in group]
        if inds != list(range(len(group))):
            raise ValueError(f'Noncontiguous node indices at angle {angle}')
        nodes = np.array([[float(r['x_mm']), float(r['z_mm'])] for r in group])
        ds = np.linalg.norm(np.diff(nodes, axis=0),axis=1)
        # Equal-length segment strip: trapezoidal quadrature of centerline COM.
        # For uniform density and section, it uses physical segment lengths.
        centers = (nodes[:-1]+nodes[1:])/2
        com = (centers*ds[:,None]).sum(axis=0)/ds.sum()
        # Approximate obstacle contact position: nearest point on sampled segments.
        t = np.linspace(0,1,41)
        pts = (nodes[:-1,None,:]*(1-t[None,:,None]) + nodes[1:,None,:]*t[None,:,None]).reshape(-1,2)
        lx,rx,h = a.step_left_mm,far_edge,a.step_height_mm
        clamped = np.clip(pts, [lx,0],[rx,h])
        dist = np.linalg.norm(pts-clamped,axis=1)
        inside = (pts[:,0]>=lx)&(pts[:,0]<=rx)&(pts[:,1]>=0)&(pts[:,1]<=h)
        # Distance from point to axis-aligned rectangle *boundary*, not interior.
        left_d = np.abs(pts[:,0]-lx); right_d=np.abs(pts[:,0]-rx)
        top_d=np.abs(pts[:,1]-h); bottom_d=np.abs(pts[:,1])
        boundary=np.column_stack([left_d,right_d,top_d,bottom_d])
        # Only face distance if projection lies on corresponding face.
        boundary[:,0] = np.where((pts[:,1]>=0)&(pts[:,1]<=h),left_d,np.inf)
        boundary[:,1] = np.where((pts[:,1]>=0)&(pts[:,1]<=h),right_d,np.inf)
        boundary[:,2] = np.where((pts[:,0]>=lx)&(pts[:,0]<=rx),top_d,np.inf)
        boundary[:,3] = np.where((pts[:,0]>=lx)&(pts[:,0]<=rx),bottom_d,np.inf)
        nearest_idx = int(np.argmin(np.where(np.isfinite(boundary),boundary,np.inf)))
        face_names=['left_wall','right_wall','top','bottom']
        point_idx,face_idx=np.unravel_index(nearest_idx,boundary.shape)
        face_distance=float(boundary[point_idx,face_idx])
        near_face = face_names[face_idx] if face_distance <= radius+0.005 else 'not_near_face'
        # This is proxy only: contact may be corner rather than face.
        complete_right = bool(np.min(nodes[:,0])-radius>far_edge)
        on_top = bool(np.any((pts[:,0]>=lx-radius)&(pts[:,0]<=rx+radius)&(np.abs(pts[:,1]-(h+radius))<=.01)))
        states.append((angle, nodes, {
            'angle_deg':angle,'com_x_mm':float(com[0]),'com_z_mm':float(com[1]),
            'xmin_mm':float(nodes[:,0].min()),'xmax_mm':float(nodes[:,0].max()),
            'zmin_mm':float(nodes[:,1].min()),'zmax_mm':float(nodes[:,1].max()),
            'estimated_upper_surface_mm':float(nodes[:,1].max()+radius),
            'front_clearance_past_far_edge_mm':float(nodes[:,0].max()-radius-far_edge),
            'rear_clearance_past_far_edge_mm':float(nodes[:,0].min()-radius-far_edge),
            'all_nodes_right_of_obstacle':complete_right,
            'any_node_near_top_proxy':on_top,
            'nearest_obstacle_face_proxy':near_face,
            'support':group[0]['support'],'anchor':int(group[0]['anchor']),
            'jump_mm':float(group[0]['jump_mm'])
        }))
    first = states[0][2]
    metrics = []
    for _,_,m in states:
        m['com_dx_from_start_mm']=m['com_x_mm']-first['com_x_mm']
        m['com_dz_from_start_mm']=m['com_z_mm']-first['com_z_mm']
        metrics.append(m)
    a.out.mkdir(parents=True, exist_ok=True);a.figures.mkdir(parents=True, exist_ok=True)
    with (a.out/'v07_motion_metrics.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(metrics[0]));writer.writeheader();writer.writerows(metrics)
    start=metrics[0];final=metrics[-1]
    summary={
        'model':'v0.7 saved-pose geometry screening, not force-certified',
        'n_states':len(states),'angle_start_deg':angles[0],'angle_end_deg':angles[-1],
        'step_height_mm':a.step_height_mm,'step_right_edge_mm':far_edge,
        'com_delta_x_mm':final['com_dx_from_start_mm'],
        'com_delta_z_mm':final['com_dz_from_start_mm'],
        'max_estimated_upper_surface_mm':max(m['estimated_upper_surface_mm'] for m in metrics),
        'last_rear_clearance_past_far_edge_mm':final['rear_clearance_past_far_edge_mm'],
        'any_state_all_nodes_right_of_obstacle':any(m['all_nodes_right_of_obstacle'] for m in metrics),
        'any_top_proximity_proxy':any(m['any_node_near_top_proxy'] for m in metrics),
        'geometry_traversal_screen_passed':bool(metrics[0]['xmax_mm']+radius<a.step_left_mm and any(m['all_nodes_right_of_obstacle'] for m in metrics)),
        'complete_traversal_certified':False,
        'limitations':['No inter-angle continuous collision certification','No contact normal reaction or Coulomb friction certification',
                       'Prescribed supports, not contact-complementarity law','Circular finite-thickness proxy']
    }
    (a.out/'v07_motion_summary.json').write_text(json.dumps(summary,indent=2))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    chosen = np.unique(np.linspace(0,len(states)-1,min(len(states),a.samples)).round().astype(int))
    fig,(ax,ax2)=plt.subplots(2,1,figsize=(10,9),gridspec_kw={'height_ratios':[1.4,1]})
    ax.add_patch(Rectangle((a.step_left_mm,0),a.step_width_mm,a.step_height_mm,facecolor='#d2a38a',edgecolor='#904d30',alpha=.5,label='1.85 mm obstacle'))
    cm=plt.get_cmap('viridis')
    for k,i in enumerate(chosen):
        ang,nd,_=states[i];ax.plot(nd[:,0],nd[:,1],'-o',linewidth=1.4,markersize=2.6,color=cm(k/max(1,len(chosen)-1)),label=f'{ang:.2f}°')
    ax.axhline(0,color='black',lw=.8)
    ax.set(xlabel='Global X (mm)',ylabel='Strip centerline Z (mm)',title='Obstacle-aware accepted poses — no traversal certified')
    ax.grid(alpha=.25);ax.legend(fontsize=8,ncol=3)
    ax.set_aspect('equal',adjustable='datalim')
    deg=[m['angle_deg'] for m in metrics]
    ax2.plot(deg,[m['com_dx_from_start_mm'] for m in metrics],label='COM ΔX (mm)')
    ax2.plot(deg,[m['com_dz_from_start_mm'] for m in metrics],label='COM ΔZ (mm)')
    ax2.plot(deg,[m['rear_clearance_past_far_edge_mm'] for m in metrics],label='rear edge − obstacle far edge (mm)')
    ax2.axhline(0,color='black',linewidth=.8)
    ax2.set(xlabel='Magnet angle (degrees)',ylabel='Position / displacement (mm)',title='Motion and full-crossing screening')
    ax2.grid(alpha=.25);ax2.legend(fontsize=9)
    fig.tight_layout();fig.savefig(a.figures/'v07_geometry_and_motion.png',dpi=170);plt.close(fig)
    fig,ax=plt.subplots(figsize=(9,4))
    ax.plot(deg,[m['estimated_upper_surface_mm'] for m in metrics],label='Max estimated upper surface (mm)')
    ax.axhline(a.step_height_mm,color='#ac4329',linestyle='--',label=f'Obstacle top = {a.step_height_mm:g} mm')
    ax.set(xlabel='Magnet angle (degrees)',ylabel='Height (mm)',title='Strip height vs obstacle height — geometry proxy')
    ax.grid(alpha=.25);ax.legend();fig.tight_layout();fig.savefig(a.figures/'v07_height_vs_obstacle.png',dpi=170);plt.close(fig)
    print('MOTION SUMMARY',json.dumps(summary,indent=2))
    print('SAVED',a.out/'v07_motion_metrics.csv',a.out/'v07_motion_summary.json',a.figures/'v07_geometry_and_motion.png')

if __name__=='__main__':
    main()
