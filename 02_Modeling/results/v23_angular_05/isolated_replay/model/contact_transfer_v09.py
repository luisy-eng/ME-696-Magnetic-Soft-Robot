"""ME696 v0.9: local candidate 8->7 contact-transfer feasibility benchmark.

Quasi-static unilateral contact diagnostic; not rolling dynamics. The v0.8
fixed-node optimization is reused with the redundant floor inequality removed.
World-space x of node 7 is preserved when the anchor is switched. A transfer
is rejected if nonpenetration, positive reaction, or force fit checks fail.
This does not model stick/slip friction at secondary contacts.
"""
from __future__ import annotations
import argparse, csv
from dataclasses import replace
from pathlib import Path
import numpy as np
from magnetic_strip import Parameters
from contact_equilibrium_v08 import (initial_configuration, solve_angle,
    reaction_audit, total_energy, ENERGY_SCALE, world_nodes, finite_difference)


def signed_forces(theta, nodes, p, anchor, extra, density):
    n=p.segments; L=p.length_m; ds=L/n
    q=np.r_[theta,nodes[0]/L]
    def f(v):
        return ENERGY_SCALE*total_energy(v[:n],p,world_nodes(v[:n],p,v[n]*L,v[n+1]*L),density)
    grad=finite_difference(f,q)
    def jx(j):
        a=np.zeros(n+2);a[:j]=-(ds/L)*np.sin(theta[:j]);a[n]=1.;return a
    def jz(j):
        a=np.zeros(n+2);a[:j]=(ds/L)*np.cos(theta[:j]);a[n+1]=1.;return a
    A=np.column_stack([jx(anchor),jz(anchor)]+[jz(j) for j in extra])
    fit,*_=np.linalg.lstsq(A,grad,rcond=None)
    residual=float(np.linalg.norm(A@fit-grad)/max(np.linalg.norm(grad),1e-10))
    force=fit/ENERGY_SCALE/L
    return force, residual


def trial(args):
    p=replace(Parameters(segments=args.segments),young_pa=84500.,
        magnetization_a_m=62000.,magnet_z_m=-.04102)
    p0=replace(p, magnet_angle_rad=np.deg2rad(90.))
    theta,anchor,anchor_x=initial_configuration(p0)
    if anchor!=8 and args.segments==12:
        raise RuntimeError(f'Expected initial node 8 in reference configuration; got {anchor}')
    print('v0.9 local contact-transfer TRIAL; NOT verified rolling')
    print('Start anchor:',anchor,'| trial transfer angle:',args.transfer_angle)
    angles=[90.,100.,101.,args.transfer_angle,102.,103.,104.,105.,107.,110.]
    angles=sorted(set(angles))
    rows=[];prev=None;transferred=False
    for angle in angles:
        pa=replace(p,magnet_angle_rad=np.deg2rad(angle))
        # At the chosen transfer orientation, solve the incoming branch first,
        # then preserve node7's *world x* while releasing node8's x/z anchors.
        if not transferred and angle>=args.transfer_angle:
            old_res,old_nodes,*_=solve_angle(pa,theta,anchor,anchor_x,args.density,args.maxiter)
            if not old_res.success: print('STOP: old branch failed');break
            new_anchor=7
            new_x=float(old_nodes[new_anchor,0])
            old_theta=old_res.x.copy()
            # Position immediately after anchor switch has the same shape,
            # provided node7 is on ground at switch. Record any discontinuity.
            old_gap7_um=float((old_nodes[7,1]-pa.thickness_m/2)*1e6)
            anchor=new_anchor;anchor_x=new_x;theta=old_theta
            transferred=True
            print(f'TRANSFER attempt at {angle:.3f}°: node7 gap before={old_gap7_um:+.6f} um; world x held={new_x*1e3:+.6f} mm')
        res,nodes,tx,tz,gap=solve_angle(pa,theta,anchor,anchor_x,args.density,args.maxiter)
        if not res.success or gap< -args.gap_tol_um:
            print(f'REJECT at {angle:.3f}°: optimizer={res.success}, penetration={gap:+.3f} um');break
        rr=reaction_audit(res.x,nodes,pa,anchor,args.density,args.contact_tol_um,args.mu)
        near=[j for j in range(p.segments+1) if j!=anchor and (nodes[j,1]-pa.thickness_m/2)*1e6<=args.contact_tol_um]
        signed,sres=signed_forces(res.x,nodes,pa,anchor,near,args.density)
        anchor_n=float(signed[1]); anchor_t=float(signed[0]);
        # Full nonnegative KKT fit is a necessary check, not a certification
        fit_ok=bool(rr['reaction_residual']<=args.residual_tol and rr['anchor_normal_n']>=-1e-12)
        # At fixed anchor, a fitted positive normal and <=mu friction are necessary,
        # but secondary tangential forces and dynamic transitions are absent.
        anchor_ratio=abs(rr['anchor_tangent_n'])/rr['anchor_normal_n'] if rr['anchor_normal_n']>1e-16 else float('inf')
        fr_ok=bool(anchor_ratio<=args.mu)
        residual=float(rr['reaction_residual'])
        gaps=(nodes[:,1]-pa.thickness_m/2)*1e6
        status='CANDIDATE_ONLY' if fit_ok and fr_ok else 'REJECT_UNBALANCED_OR_FRICTION'
        if transferred and not fit_ok: status='REJECT_TRANSFER_FORCE_BALANCE'
        row=dict(angle_deg=angle,anchor=anchor,anchor_world_x_mm=anchor_x*1e3,
          x_reference_mm=tx*1e3,node7_gap_um=float(gaps[7]),node8_gap_um=float(gaps[8]),
          min_gap_um=float(gap),contact_nodes=';'.join(map(str,[anchor]+near)),
          anchor_normal_signed_uN=anchor_n*1e6,anchor_normal_bounded_uN=rr['anchor_normal_n']*1e6,
          total_normal_uN=rr['sum_normal_n']*1e6,force_residual=residual,
          signed_force_residual=sres,apparent_t_over_total_n=rr['t_over_n'],apparent_t_over_anchor_n=anchor_ratio,status=status)
        rows.append(row)
        print(f'{angle:7.3f}° anchor={anchor} gap8={gaps[8]:+.4f} um '
          f'normal={anchor_n*1e6:+.2f} uN KKT={residual:.3e} '
          f'x={tx*1e3:+.4f} mm {status}',flush=True)
        theta=res.x.copy()
        if status!='CANDIDATE_ONLY':
            print('STOP: no extrapolation past failed force/friction audit');break
    out=Path(__file__).resolve().parent.parent/'results';out.mkdir(parents=True,exist_ok=True)
    path=out/'v09_transfer_trial.csv'
    if rows:
        with path.open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
        print('SAVED:',path)
    print('All accepted rows are candidate static equilibria, NOT validated rolling or contact transfer.')
    return rows

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--transfer-angle',type=float,default=101.8)
    parser.add_argument('--segments',type=int,default=12)
    parser.add_argument('--density',type=float,default=1800.)
    parser.add_argument('--mu',type=float,default=.35)
    parser.add_argument('--maxiter',type=int,default=1500)
    parser.add_argument('--gap-tol-um',type=float,default=.05)
    parser.add_argument('--contact-tol-um',type=float,default=.25)
    parser.add_argument('--residual-tol',type=float,default=.01)
    trial(parser.parse_args())
