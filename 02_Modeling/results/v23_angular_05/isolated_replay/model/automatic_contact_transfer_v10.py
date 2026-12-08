"""ME696 v0.10: automatic FIRST 8->7 contact-transfer event, local benchmark.

Computes the event angle from a sign change in the OLD anchor normal reaction;
checks the target contact and continuity before attempting a branch switch.
Quasi-static candidate ONLY, no coupled Coulomb slip/rolling dynamics.
Requires locally CORRECTED contact_equilibrium_v08.py (anchor inequality removed).
"""
from __future__ import annotations
import argparse, csv
from dataclasses import replace
from pathlib import Path
import numpy as np
from magnetic_strip import Parameters
from contact_equilibrium_v08 import (initial_configuration, solve_angle,
                                      reaction_audit, anchored_nodes)
from contact_transfer_v09 import signed_forces


def candidate(p, angle, theta, anchor, ax, args):
    pa=replace(p, magnet_angle_rad=np.deg2rad(angle))
    res,nodes,tx,tz,gap=solve_angle(pa,theta,anchor,ax,args.density,args.maxiter)
    if not res.success or gap < -args.gap_tol_um:
        raise RuntimeError(f'inadmissible optimizer solution at {angle:.6f} deg: {res.message}, min gap {gap:.5f} um')
    gaps=(nodes[:,1]-p.thickness_m/2)*1e6
    near=[j for j in range(p.segments+1) if j!=anchor and gaps[j]<=args.contact_tol_um]
    signed,sres=signed_forces(res.x,nodes,pa,anchor,near,args.density)
    rr=reaction_audit(res.x,nodes,pa,anchor,args.density,args.contact_tol_um,args.mu)
    return dict(angle=angle,theta=res.x,nodes=nodes,tx=tx,ax=ax,anchor=anchor,gaps=gaps,
                near=near,signed=signed,sres=sres,rr=rr)


def acceptable(c,args):
    rr=c['rr']
    if rr['reaction_residual']>args.residual_tol or rr['anchor_normal_n']<=args.normal_tol_n:
        return False
    # Anchor-only friction screen; necessary trial, never sufficient proof.
    ratio=abs(rr['anchor_tangent_n'])/rr['anchor_normal_n']
    return ratio<=args.mu


def row(c, phase, jump_um=float('nan')):
    rr=c['rr'];an=c['anchor'];g=c['gaps']
    return dict(phase=phase,angle_deg=c['angle'],anchor=an,
      anchor_world_x_mm=c['ax']*1e3,reference_x_mm=c['tx']*1e3,
      node7_gap_um=float(g[7]),node8_gap_um=float(g[8]),
      min_gap_um=float(g.min()),near_nodes=';'.join(map(str,c['near'])),
      signed_anchor_normal_uN=float(c['signed'][1])*1e6,
      signed_fit_residual=c['sres'],bounded_anchor_normal_uN=rr['anchor_normal_n']*1e6,
      kkt_fit_residual=rr['reaction_residual'],
      anchor_friction_ratio=(abs(rr['anchor_tangent_n'])/rr['anchor_normal_n'] if rr['anchor_normal_n']>1e-18 else float('inf')),
      same_angle_jump_um=jump_um,physical_rolling_certified=False)


def run(args):
    p=replace(Parameters(segments=args.segments),young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
    p0=replace(p,magnet_angle_rad=np.deg2rad(args.start_deg))
    theta,anchor,ax=initial_configuration(p0)
    if args.segments!=12 or anchor!=8:
        raise RuntimeError('This local event experiment is validated for 12 segments and initial anchor 8 only.')
    print('v0.10 AUTOMATIC FIRST-CONTACT EVENT TEST — not physical rolling')
    print('Initial anchor:',anchor,'| target not prescribed')
    rows=[]
    prev=candidate(p,args.start_deg,theta,anchor,ax,args)
    rows.append(row(prev,'old_branch'))
    if prev['signed'][1]<=0: raise RuntimeError('Start anchor already non-supporting')
    event=None
    steps=int(np.ceil((args.end_deg-args.start_deg)/args.step_deg))
    for k in range(1,steps+1):
        angle=min(args.end_deg,args.start_deg+k*args.step_deg)
        curr=candidate(p,angle,prev['theta'],anchor,ax,args)
        print(f'{angle:7.3f}° old-anchor N={curr["signed"][1]*1e6:+9.3f} uN  '
              f'KKT={curr["rr"]["reaction_residual"]:.2e} contacts={curr["near"]}')
        if prev['signed'][1]>0 and curr['signed'][1]<=0:
            lo,hi=prev,curr
            for _ in range(args.max_bisect):
                if hi['angle']-lo['angle'] <= args.angle_tol_deg: break
                mid=candidate(p,(lo['angle']+hi['angle'])/2,lo['theta'],anchor,ax,args)
                if mid['signed'][1]>0: lo=mid
                else: hi=mid
            event=candidate(p,(lo['angle']+hi['angle'])/2,lo['theta'],anchor,ax,args)
            break
        rows.append(row(curr,'old_branch'))
        prev=curr
    if event is None:
        print('NO EVENT: no old-anchor normal sign crossing in angular range')
        write(rows);return rows
    print(f'EVENT bracket [{lo["angle"]:.6f}, {hi["angle"]:.6f}] deg; midpoint {event["angle"]:.6f} deg')
    if event['sres']>args.residual_tol:
        print('REJECT: signed force fit inconsistent at event');write(rows);return rows
    support=[(float(f),j) for f,j in zip(event['signed'][2:],event['near']) if f>0]
    if not support:
        print('REJECT: no positive near-ground successor support');write(rows);return rows
    support.sort(reverse=True)
    _,new_anchor=support[0]
    if new_anchor!=7:
        print(f'REJECT: candidate target {new_anchor}; only first 8->7 mode is implemented');write(rows);return rows
    if abs(event['gaps'][new_anchor])>args.transfer_gap_tol_um:
        print(f'REJECT: new anchor has {event["gaps"][new_anchor]:+.6f} um gap');write(rows);return rows
    new_ax=float(event['nodes'][new_anchor,0])
    pa=replace(p,magnet_angle_rad=np.deg2rad(event['angle']))
    instant_nodes,_,_=anchored_nodes(event['theta'],pa,new_anchor,new_ax)
    reset_um=float(np.max(np.linalg.norm(instant_nodes-event['nodes'],axis=1)))*1e6
    post=candidate(p,event['angle'],event['theta'],new_anchor,new_ax,args)
    relax_um=float(np.max(np.linalg.norm(post['nodes']-event['nodes'],axis=1)))*1e6
    print(f'TRANSFER {anchor}->{new_anchor} at {event["angle"]:.6f}° '
          f'| instant reset={reset_um:.6g} um | equilibration={relax_um:.6g} um')
    if reset_um>args.jump_tol_um or relax_um>args.jump_tol_um or not acceptable(post,args):
        print('REJECT: continuity, equilibrium or simplified anchor friction screen failed');write(rows);return rows
    rows.append(row(event,'event_old'))
    rows.append(row(post,'event_new',relax_um))
    print(f'ACCEPT CANDIDATE new anchor={new_anchor}, KKT={post["rr"]["reaction_residual"]:.2e}')
    theta=post['theta']
    for angle in np.arange(np.ceil(event['angle']),args.end_deg+0.0001,args.post_step_deg):
        if angle<=event['angle']+1e-8: continue
        nxt=candidate(p,float(angle),theta,new_anchor,new_ax,args)
        if not acceptable(nxt,args):
            rr = nxt['rr']
            normal = rr['anchor_normal_n']
            ratio = (
                abs(rr['anchor_tangent_n']) / normal
                if normal > 0 else float('inf')
            )
            print("\n=== CONTACT FAILURE DIAGNOSTIC ===")
            print(f"Angle: {angle:.3f} deg")
            print(f"Anchor: {new_anchor}")
            print(f"Nearby nodes: {nxt['near']}")
            print(f"Minimum gap: {nxt['gaps'].min():.6f} um")
            print(f"Anchor normal: {normal*1e6:+.6f} uN")
            print(f"Anchor tangent: {rr['anchor_tangent_n']*1e6:+.6f} uN")
            print(f"Apparent friction ratio: {ratio:.6f}")
            print(f"Assumed mu: {args.mu:.6f}")
            print(f"KKT residual: {rr['reaction_residual']:.6e}")
            print(f"Signed anchor normal: {nxt['signed'][1]*1e6:+.6f} uN")
            print(f"Signed-fit residual: {nxt['sres']:.6e}")
            print("==================================\n")
            print(f'STOP at {angle:.3f}°: new anchor screen failed')
            break
        rows.append(row(nxt,'new_branch'))
        print(f'{angle:7.3f}° anchor={new_anchor} gap8={nxt["gaps"][8]:+.4f} um '
              f'KKT={nxt["rr"]["reaction_residual"]:.2e}')
        theta=nxt['theta']
    write(rows)
    print('Candidate quasi-static transfer only; no contact dynamics or rolling certification.')
    return rows


def write(rows):
    path=Path(__file__).resolve().parent.parent/'results'/'v10_auto_transfer.csv'
    path.parent.mkdir(parents=True,exist_ok=True)
    if rows:
        with path.open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]))
            writer.writeheader();writer.writerows(rows)
        print('SAVED:',path)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--segments',type=int,default=12)
    ap.add_argument('--start-deg',type=float,default=90.)
    ap.add_argument('--end-deg',type=float,default=110.)
    ap.add_argument('--step-deg',type=float,default=1.)
    ap.add_argument('--post-step-deg',type=float,default=1.)
    ap.add_argument('--angle-tol-deg',type=float,default=.01)
    ap.add_argument('--max-bisect',type=int,default=16)
    ap.add_argument('--density',type=float,default=1800.)
    ap.add_argument('--mu',type=float,default=.35)
    ap.add_argument('--maxiter',type=int,default=1500)
    ap.add_argument('--gap-tol-um',type=float,default=.05)
    ap.add_argument('--contact-tol-um',type=float,default=.25)
    ap.add_argument('--transfer-gap-tol-um',type=float,default=.05)
    ap.add_argument('--jump-tol-um',type=float,default=1.)
    ap.add_argument('--residual-tol',type=float,default=.01)
    ap.add_argument('--normal-tol-n',type=float,default=1e-12)
    args=ap.parse_args()
    if args.step_deg<=0 or args.post_step_deg<=0 or args.end_deg<=args.start_deg:
        ap.error('invalid angles or step size')
    run(args)
