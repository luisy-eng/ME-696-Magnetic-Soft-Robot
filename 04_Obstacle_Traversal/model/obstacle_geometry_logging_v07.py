#!/usr/bin/env python3
"""ME696 v0.7: obstacle-constrained equilibrium continuation with full node-coordinate logging.

Starts from a v0.5 *accepted* geometry at a selected angle and evaluates smaller
angular increments. Uses the same v0.4 energy and nonpenetration constraints.
Keeps the previous floor anchor first; attempts alternate support modes only if
needed. No Coulomb/contact-complementarity certification or crossing claim.
"""
import argparse
import csv
import json
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.optimize import minimize
from obstacle_support_transition_v04 import (
    geom_at, sample_segments, box_sd, solve_candidate, supports_from_seed,
)
from obstacle_adaptive_continuation_v05 import interpolate_baseline


def saved_seed(path, angle=None):
    with path.open(newline='') as f:
        rows=list(csv.DictReader(f))
    if not rows: raise ValueError(f'No geometries in {path}')
    angles=sorted(set(float(r['angle_deg']) for r in rows))
    target=angles[-1] if angle is None else min(angles,key=lambda x:abs(x-angle))
    if angle is not None and abs(target-angle)>1e-5:
        raise ValueError(f'No exact saved accepted pose at {angle}; nearest {target}')
    matching=sorted((r for r in rows if abs(float(r['angle_deg'])-target)<1e-7),key=lambda x:int(x['node']))
    if [int(r['node']) for r in matching]!=list(range(len(matching))):
        raise ValueError('Geometry nodes must be contiguous and zero-indexed')
    nodes=np.array([(float(r['x_mm']),float(r['z_mm'])) for r in matching])*1e-3
    anchor=int(matching[0]['anchor']); mode=matching[0]['support']
    theta=np.unwrap(np.arctan2(np.diff(nodes[:,1]),np.diff(nodes[:,0])))
    return {'angle_deg':target,'nodes':nodes,'theta':theta,'anchor':anchor,'support':mode,
            'point':tuple(nodes[anchor])}


def detailed_gaps(nodes,p,left,right,height,nsub):
    pts=sample_segments(nodes,nsub); radius=p.thickness_m/2
    floor=float(np.min(pts[:,1]-radius))*1e3
    box=float(np.min(box_sd(pts,left,right,height)-radius))*1e3
    # A proximity indicator, not a contact-force determination.
    left_wall=(left-radius-pts[:,0])*1e3
    wallmask=(pts[:,1]>=radius) & (pts[:,1]<=height-radius) & (pts[:,0] <= left)
    wall=float(np.min(np.abs(left_wall[wallmask]))) if np.any(wallmask) else None
    topmask=(pts[:,0]>=left) & (pts[:,0]<=right)
    top=float(np.min(np.abs((pts[topmask,1]-radius-height)*1e3))) if np.any(topmask) else None
    return {'floor_gap_mm':floor,'obstacle_gap_mm':box,
            'left_wall_distance_mm':wall,'top_distance_mm':top}


def try_same_branch(row,pa,prev,left,right,height,args):
    # The position is fixed here: we test onset and continuation, not slip.
    sol=solve_candidate(row,pa,prev['anchor'],prev['support'],prev['point'],prev['theta'],
                        left,right,height,args.subdivisions,args.maxiter)
    jump=float(np.max(np.linalg.norm(sol['nodes']-prev['nodes'],axis=1))*1e3)
    sol.update({'point':prev['point'],'jump_mm':jump})
    return sol


def try_support_transition(row,nd,pa,prev,left,right,height,args):
    # Diagnose candidate support changes but NEVER teleport anchors or bypass the jump gate.
    modes=supports_from_seed(row,nd,pa,left,right,height,prev,limit=args.max_candidates)
    fits=[]; logs=[]
    for j,mode,point in modes:
        if j==prev['anchor'] and mode==prev['support']:continue
        sol=solve_candidate(row,pa,j,mode,point,prev['theta'],left,right,height,
                            args.subdivisions,args.maxiter)
        jump=float(np.max(np.linalg.norm(sol['nodes']-prev['nodes'],axis=1))*1e3)
        sol.update(point=tuple(point),jump_mm=jump)
        logs.append({'anchor':j,'mode':mode,'accepted':bool(sol['accepted']),
                     'jump_mm':jump,'gap_mm':sol['obstacle_gap_mm']})
        if sol['accepted'] and jump <= args.max_node_jump_mm:fits.append(sol)
    return (min(fits,key=lambda s:(s['jump_mm'],s['energy_scaled'])) if fits else None),logs


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--baseline',required=True,type=Path)
    ap.add_argument('--model-dir',required=True,type=Path)
    ap.add_argument('--seed-geometry',required=True,type=Path,
                    help='v05_node_geometry.csv from v05_fine_test (accepted states only)')
    ap.add_argument('--seed-angle',type=float,default=None)
    ap.add_argument('--out',required=True,type=Path); ap.add_argument('--figures',required=True,type=Path)
    ap.add_argument('--end-angle',type=float,default=166.)
    ap.add_argument('--initial-step-deg',type=float,default=.05)
    ap.add_argument('--min-step-deg',type=float,default=.00625)
    ap.add_argument('--max-node-jump-mm',type=float,default=.5)
    ap.add_argument('--maxiter',type=int,default=300)
    ap.add_argument('--subdivisions',type=int,default=12)
    ap.add_argument('--max-candidates',type=int,default=14)
    ap.add_argument('--max-total-attempts',type=int,default=100)
    ap.add_argument('--height-mm',type=float,default=1.85)
    ap.add_argument('--step-left-mm',type=float,default=2.0)
    ap.add_argument('--step-width-mm',type=float,default=.35)
    ap.add_argument('--contact-tolerance-mm',type=float,default=.005)
    ap.add_argument('--try-alternate-supports',action='store_true',
                    help='Try candidate wall/top/floor supports on failure; no friction certification')
    a=ap.parse_args()
    if not a.model_dir.is_dir() or not a.baseline.is_file() or not a.seed_geometry.is_file():
        ap.error('Missing model directory, baseline, or v05 accepted node geometry')
    if a.height_mm<1.85 or a.step_width_mm<=0 or a.initial_step_deg<=0 or a.min_step_deg<=0:
        ap.error('Invalid geometry or step size')
    sys.path.insert(0,str(a.model_dir.resolve()))
    from magnetic_strip import Parameters
    p=replace(Parameters(segments=12),young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
    left,right,height=a.step_left_mm/1000,(a.step_left_mm+a.step_width_mm)/1000,a.height_mm/1000
    seed=saved_seed(a.seed_geometry,a.seed_angle)
    if len(seed['theta'])!=p.segments:ap.error('Seed geometry does not match model segments')
    if seed['angle_deg']>=a.end_angle:ap.error('End angle must exceed seed angle')
    with a.baseline.open(newline='') as f:base_rows=list(csv.DictReader(f))
    base_rows.sort(key=lambda r:float(r['angle_deg']))
    a.out.mkdir(parents=True,exist_ok=True);a.figures.mkdir(parents=True,exist_ok=True)
    valid=[];attempts=[];prev=seed;current=seed['angle_deg'];step=a.initial_step_deg
    geometry=[]
    def save_nodes(state, jump):
        angle=float(state['angle_deg']); nodes=state['nodes']*1e3
        for idx,(x,z) in enumerate(nodes):
            geometry.append(dict(angle_deg=angle,node=idx,x_mm=float(x),z_mm=float(z),
                                 anchor=state['anchor'],support=state['support'],jump_mm=float(jump)))
    save_nodes(seed,0.)
    start_diag=detailed_gaps(seed['nodes'],p,left,right,height,a.subdivisions)
    valid.append(dict(angle_deg=current,anchor=prev['anchor'],support=prev['support'],
                      jump_mm=0.,**start_diag))
    status='angle_window_unfinished'; near_event=None; last_failure=None
    if start_diag['floor_gap_mm'] < -.002 or start_diag['obstacle_gap_mm'] < -.002:
        raise ValueError('v05 seed is penetrating at v06 sampling resolution; cannot continue')
    for k in range(a.max_total_attempts):
        ang=min(current+step,a.end_angle)
        row,nd,_=interpolate_baseline(base_rows,ang,p.segments)
        pa=replace(p,magnet_angle_rad=np.deg2rad(ang))
        sol=try_same_branch(row,pa,prev,left,right,height,a)
        modes=[];branch='same_fixed_support'
        accepted=bool(sol['accepted'] and sol['jump_mm']<=a.max_node_jump_mm)
        if not accepted and a.try_alternate_supports:
            alternative,modes=try_support_transition(row,nd,pa,prev,left,right,height,a)
            if alternative is not None:
                sol=alternative;accepted=True;branch='alternate_prescribed_support'
        attempt=dict(angle_deg=ang,step_deg=step,accepted=accepted,branch=branch,
                     jump_mm=sol['jump_mm'],min_gap_mm=sol['obstacle_gap_mm'],
                     optimizer_message=sol['message'],alternate_mode_counts=len(modes))
        attempts.append(attempt)
        if accepted:
            prev={'nodes':sol['nodes'],'theta':sol['theta'],'anchor':sol['anchor'],
                  'support':sol['support'],'point':sol['point'],'angle_deg':ang}
            current=ang
            g=detailed_gaps(sol['nodes'],p,left,right,height,a.subdivisions)
            valid.append(dict(angle_deg=ang,anchor=sol['anchor'],support=sol['support'],
                              jump_mm=sol['jump_mm'],**g))
            save_nodes(prev,sol['jump_mm'])
            print(f"PASS angle={ang:.5f} support={sol['support']} node={sol['anchor']} "
                  f"jump={sol['jump_mm']:.4f}mm obstacle_gap={g['obstacle_gap_mm']:.6f}mm")
            if g['obstacle_gap_mm'] <= a.contact_tolerance_mm and near_event is None:
                near_event={'angle_deg':ang,'gap_mm':g['obstacle_gap_mm'],
                            'support':sol['support'],'qualifier':'proximity only; contact force not certified'}
            if current >= a.end_angle-1e-10:
                status='end_angle_reached';break
        else:
            last_failure=dict(angle_deg=ang,from_angle_deg=current,
                              attempted_step_deg=step,jump_mm=sol['jump_mm'],
                              solver_success=sol['success'],optimizer_message=sol['message'],
                              alternate_modes=modes)
            print(f"RETRY angle={ang:.5f} jump={sol['jump_mm']:.4f}mm "
                  f"solver={sol['success']} next_step={step/2:.6f}°")
            if step/2<a.min_step_deg-1e-10:
                status='minimum_step_reached';break
            step/=2
    else:status='max_attempts_reached'
    with (a.out/'v07_node_geometry.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=['angle_deg','node','x_mm','z_mm','anchor','support','jump_mm'])
        w.writeheader();w.writerows(geometry)
    with (a.out/'v07_contact_event_path.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(valid[0]));w.writeheader();w.writerows(valid)
    with (a.out/'v07_attempt_log.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=['angle_deg','step_deg','accepted','branch','jump_mm','min_gap_mm','optimizer_message','alternate_mode_counts']);w.writeheader();w.writerows(attempts)
    summary={'model':'v0.7 full geometry logging of v0.6 contact-event solver','status':status,
             'starting_seed_angle_deg':seed['angle_deg'],'last_accepted_angle_deg':current,
             'accepted_increment_count':len(valid)-1,'attempts':len(attempts),
             'closest_obstacle_gap_mm':min(v['obstacle_gap_mm'] for v in valid),
             'first_near_contact_sample':near_event,'last_failure':last_failure,
             'height_mm':a.height_mm,'complete_traversal':False,'node_geometry_saved':True,
             'contact_force_certified':False,'friction_certified':False,
             'support_transfer_certified':False,
             'limitations':['original v0.4 prescribed contact geometry and energy',
                            'fixed-support continuation is not sliding or climbing',
                            'sampled segment-distance collision test with circular-radius strip approximation',
                            'contact proximity does not imply positive normal reaction',
                            'independent proposed alternate supports are not complementarity dynamics',
                            'no full-step crossing or phase-path verification']}
    (a.out/'v07_summary.json').write_text(json.dumps(summary,indent=2))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(8,4.5))
    ax.plot([r['angle_deg'] for r in valid],[r['obstacle_gap_mm'] for r in valid],'.-',label='Minimum obstacle gap')
    ax.axhline(0,color='black',lw=1,label='Geometric contact (0 gap)')
    ax.axhline(a.contact_tolerance_mm,color='gray',ls='--',label='Proximity threshold')
    ax.set(xlabel='Magnet angle (degrees)',ylabel='Sampled obstacle clearance (mm)',
           title='v0.7 Obstacle clearance — traversal NOT demonstrated')
    ax.grid(alpha=.25);ax.legend();fig.tight_layout();fig.savefig(a.figures/'v07_contact_event.png',dpi=170);plt.close(fig)
    print('SUMMARY',json.dumps(summary,indent=2));print('SAVED',a.out/'v07_summary.json')


if __name__=='__main__':main()
