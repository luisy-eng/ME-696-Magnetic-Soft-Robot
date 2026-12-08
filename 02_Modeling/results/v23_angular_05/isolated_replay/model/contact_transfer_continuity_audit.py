"""Audit geometry at prescribed v0.9 node-8 to node-7 contact transfer.

No physics is changed. This tests instantaneous geometry resets and the
re-equilibration jump at identical magnet angle, with clear diagnostic limits.
Run: python3 model/contact_transfer_continuity_audit.py
"""
from __future__ import annotations
import argparse
import csv
from dataclasses import replace
from pathlib import Path
import numpy as np
from magnetic_strip import Parameters
from contact_equilibrium_v08 import initial_configuration, solve_angle, anchored_nodes, reaction_audit


def metrics(a,b):
    d=np.linalg.norm(a-b,axis=1)*1e6
    return float(d.max()),float(np.sqrt(np.mean(d**2))),int(np.argmax(d))


def run(args):
    p=replace(Parameters(segments=args.segments),young_pa=84500.,
              magnetization_a_m=62000.,magnet_z_m=-.04102)
    initial=replace(p,magnet_angle_rad=np.deg2rad(90.))
    theta,old_anchor,old_anchor_x=initial_configuration(initial)
    new_anchor=old_anchor-1
    if new_anchor<0:raise ValueError('Need a valid preceding node for transfer')
    rows=[]
    for ang in [90.,100.,101.,args.transfer_angle]:
        pa=replace(p,magnet_angle_rad=np.deg2rad(ang))
        res,nodes,tx,tz,gap=solve_angle(pa,theta,old_anchor,old_anchor_x,args.density,args.maxiter)
        if not res.success or gap < -args.penetration_tol_um:
            raise RuntimeError(f'Old branch failed at {ang} deg: {res.message}, min gap={gap}')
        theta=res.x.copy()
    before=nodes.copy()
    gap_new_before=float((before[new_anchor,1]-p.thickness_m/2)*1e6)
    new_anchor_x=float(before[new_anchor,0])
    instantaneous,_,_=anchored_nodes(theta,pa,new_anchor,new_anchor_x)
    reset_max,reset_rms,reset_node=metrics(before,instantaneous)
    post,nodes_after,tx,tz,gap_after=solve_angle(pa,theta,new_anchor,new_anchor_x,args.density,args.maxiter)
    if not post.success or gap_after < -args.penetration_tol_um:
        raise RuntimeError(f'New branch failed: {post.message}, min gap={gap_after}')
    jump_max,jump_rms,jump_node=metrics(before,nodes_after)
    rr=reaction_audit(post.x,nodes_after,pa,new_anchor,args.density,args.contact_tol_um,args.mu)
    row={
        'angle_deg':args.transfer_angle,'old_anchor':old_anchor,'new_anchor':new_anchor,
        'pretransfer_new_anchor_gap_um':gap_new_before,
        'instant_reset_max_um':reset_max,'instant_reset_rms_um':reset_rms,
        'instant_reset_max_node':reset_node,
        'same_angle_reequilibrated_jump_max_um':jump_max,
        'same_angle_reequilibrated_jump_rms_um':jump_rms,
        'same_angle_reequilibrated_jump_max_node':jump_node,
        'post_min_floor_gap_um':gap_after,
        'post_normal_n':rr['sum_normal_n'],
        'post_kkt_residual':rr['reaction_residual'],
        'geometry_reset_below_tolerance':reset_max<=args.continuity_tol_um,
        'equilibrium_jump_below_tolerance':jump_max<=args.continuity_tol_um,
        'post_force_fit_below_tolerance':rr['reaction_residual']<=args.residual_tol,
    }
    print('=== v0.9 CONTACT-TRANSFER CONTINUITY AUDIT ===')
    for k,v in row.items():print(f'{k}: {v}')
    print('NOTE: continuity tolerance is a numerical screening parameter, not an empirical physical limit.')
    print('NOTE: post-transfer force fit does not certify friction/slip or dynamically accessible motion.')
    out=Path(__file__).resolve().parent.parent/'results'
    out.mkdir(exist_ok=True,parents=True)
    target=out/'v09_continuity_audit.csv'
    with target.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(row));w.writeheader();w.writerow(row)
    print('SAVED:',target)
    return row

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--transfer-angle',type=float,default=101.8)
    parser.add_argument('--segments',type=int,default=12)
    parser.add_argument('--density',type=float,default=1800.)
    parser.add_argument('--mu',type=float,default=.35)
    parser.add_argument('--contact-tol-um',type=float,default=.25)
    parser.add_argument('--penetration-tol-um',type=float,default=.05)
    parser.add_argument('--continuity-tol-um',type=float,default=1.)
    parser.add_argument('--residual-tol',type=float,default=.01)
    parser.add_argument('--maxiter',type=int,default=1500)
    run(parser.parse_args())
