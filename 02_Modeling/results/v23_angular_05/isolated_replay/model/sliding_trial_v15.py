"""ME696 v0.15: LOCAL MIXED-CONTACT SLIP-DIRECTION TRIAL.

Test mode: material node 0 slides along the ground, node 12 remains pinned
in horizontal position, both endpoints have vertical zero gap. Optimize
link angles and node-0 x displacement under the two endpoint constraints,
using an iterated *estimated* node-0 friction force.

This is a conditional quasi-static mode test, NOT a validated sliding solver,
complementarity implementation, unique contact solution, or rolling prediction.
No inertia, contact impacts, dynamic path, calibrated mu, or proof of stability.
"""
from __future__ import annotations
import argparse, csv
from dataclasses import replace
from pathlib import Path
import numpy as np
from scipy.optimize import minimize, nnls
import multi_event_contact_v13 as v13
from magnetic_strip import Parameters
from contact_equilibrium_v08 import (ENERGY_SCALE, world_nodes, total_energy,
    finite_difference)


def get_reference(angle=326.):
    """Replay the unmodified v0.13 continuation; capture the selected candidate."""
    cache = {}
    old = v13.evaluate
    old_save = v13.save
    def capture(*args, **kwargs):
        r=old(*args, **kwargs)
        if abs(r['angle']-angle)<1e-8 and r['anchor']==0:
            cache['state']=r
        return r
    v13.evaluate=capture
    v13.save=lambda *unused: None  # do not overwrite prior v0.13 CSVs
    try:
        ap=argparse.Namespace(segments=12,start_deg=90.,end_deg=angle,step_deg=1.,
            print_every_deg=100.,density=1800.,mu=.35,maxiter=1500,gap_tol_um=.05,
            contact_tol_um=.25,transfer_gap_tol_um=.05,jump_tol_um=1.,
            cone_residual_tol=.01,signed_residual_tol=.01,normal_tol_n=1e-12,
            release_normal_tol_uN=1.,signed_normal_tolerance_uN=.05,
            angle_tol_deg=.005,max_bisect=18)
        v13.run(ap)
    finally:
        v13.evaluate=old
        v13.save=old_save
    if 'state' not in cache:
        raise RuntimeError('Reference state was not captured; v0.13 branch failed')
    return cache['state']


def geom(q, p):
    n=p.segments
    # node 0 z is eliminated via contact constraint, x0 is free.
    return world_nodes(q[:n],p,q[n]*p.length_m,p.thickness_m/2)


def force_fit(q,p,density,mu,slip_sign):
    """Mode-restricted fit: T0 = -sign*mu*N0; N0,N12>=0,
    at node12 |T12|<=mu*N12. Other nodes have no fitted contact force.
    All quantities are *postprocessed*; fit residual must be screened.
    """
    n=p.segments; L=p.length_m; ds=L/n
    pts=geom(q,p)
    full=np.r_[q[:n],q[n],pts[0,1]/L]
    def E(v):
        return ENERGY_SCALE*total_energy(v[:n],p,
            world_nodes(v[:n],p,v[n]*L,v[n+1]*L),density)
    grad=finite_difference(E,full)
    def jx(j):
        a=np.zeros(n+2);a[:j]=-(ds/L)*np.sin(q[:j]);a[n]=1.;return a
    def jz(j):
        a=np.zeros(n+2);a[:j]=(ds/L)*np.cos(q[:j]);a[n+1]=1.;return a
    # One ray for sliding contact node0, and 2 rays spanning node12 cone.
    rays=np.column_stack([jz(0)-slip_sign*mu*jx(0),
                          jz(n)+mu*jx(n), jz(n)-mu*jx(n)])
    w,_=nnls(rays,grad,maxiter=10000)
    residual=float(np.linalg.norm(rays@w-grad)/max(np.linalg.norm(grad),1e-10))
    N0=w[0]/ENERGY_SCALE/L
    N12=(w[1]+w[2])/ENERGY_SCALE/L
    T0=-slip_sign*mu*N0
    T12=mu*(w[1]-w[2])/ENERGY_SCALE/L
    return residual,N0,N12,T0,T12


def solve_mode(prev_q, p, x12_pin, x0_previous, normal_guess, mu, slip_sign,
               density, maxiter=1000):
    L=p.length_m
    # Friction work is a local linearized incremental term; N is iterated.
    N=max(normal_guess,1e-12)
    q=prev_q.copy()
    records=[]
    for it in range(5):
        def objective(v):
            nodes=geom(v,p)
            potential=total_energy(v[:p.segments],p,nodes,density)
            # + mu*N*slip_sign*(x0-x0_previous) is resistance to prescribed slip.
            return ENERGY_SCALE*(potential+mu*N*slip_sign*(nodes[0,0]-x0_previous))
        def equalities(v):
            nodes=geom(v,p)
            return np.array([(nodes[-1,0]-x12_pin)/L,
                             (nodes[-1,1]-p.thickness_m/2)/L])
        def inequalities(v):
            nodes=geom(v,p)
            return (nodes[1:-1,1]-p.thickness_m/2)*1e6
        res=minimize(objective,q,method='SLSQP',
            constraints=[{'type':'eq','fun':equalities},
                         {'type':'ineq','fun':inequalities}],
            options={'maxiter':maxiter,'ftol':1e-9})
        q=np.asarray(res.x,float)
        pts=geom(q,p)
        r,n0,n12,t0,t12=force_fit(q,p,density,mu,slip_sign)
        shift_um=float((pts[0,0]-x0_previous)*1e6)
        egap=float(np.max(np.abs(equalities(q)))*L*1e6)
        mingap=float(np.min((pts[:,1]-p.thickness_m/2))*1e6)
        records.append(dict(iter=it,success=bool(res.success),message=str(res.message),
            x0_shift_um=shift_um,mode_residual=r,N0_uN=n0*1e6,N12_uN=n12*1e6,
            T0_uN=t0*1e6,T12_uN=t12*1e6,eq_gap_um=egap,min_gap_um=mingap))
        if not res.success or egap>0.05 or mingap<-.05:
            break
        if abs(n0-N)/max(abs(N),1e-12)<.005:
            break
        N=.5*N+.5*n0
    return q,pts,records[-1],records


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--start-deg',type=float,default=326.)
    ap.add_argument('--end-deg',type=float,default=332.)
    ap.add_argument('--step-deg',type=float,default=1.)
    ap.add_argument('--mu',type=float,default=.35)
    ap.add_argument('--density',type=float,default=1800.)
    ap.add_argument('--slip-direction',choices=['positive','negative','both'],default='both')
    args=ap.parse_args()
    if args.start_deg!=326 or args.end_deg<args.start_deg or args.mu<0 or args.step_deg<=0:
        ap.error('This benchmark requires --start-deg 326 and nonnegative mu and increasing angles')
    baseline=get_reference(args.start_deg)
    old_nodes=baseline['nodes'];p=replace(Parameters(segments=12),young_pa=84500.,
        magnetization_a_m=62000.,magnet_z_m=-.04102)
    print('\n=== v0.15 CONDITIONAL SLIDING CONTACT MODE TEST ===')
    print('Reference: 326 degrees, anchor node0, secondary node12 at floor.')
    print('Mode: node12 pinned X and Z; node0 fixed Z but free X; assumed slip sign.')
    print('This test does NOT establish physical sliding or rolling.')
    rows=[]
    choices=([-1,1] if args.slip_direction=='both' else [1 if args.slip_direction=='positive' else -1])
    for s in choices:
        q=np.r_[baseline['theta'],old_nodes[0,0]/p.length_m]
        x12=float(old_nodes[-1,0]);x0=float(old_nodes[0,0]);
        N=baseline['cone']['forces'].get(0,(50e-6,0))[0]
        print('\nTRIAL DIRECTION:', 'positive X' if s>0 else 'negative X')
        for ang in np.arange(args.start_deg+args.step_deg,args.end_deg+args.step_deg*.25,args.step_deg):
            pa=replace(p,magnet_angle_rad=np.deg2rad(float(ang)))
            qnext,pts,r,_=solve_mode(q,pa,x12,x0,N,args.mu,s,args.density)
            slip_ok=s*r['x0_shift_um']>1e-4
            numerical_ok=r['success'] and r['eq_gap_um']<=.05 and r['min_gap_um']>=-.05
            fit_ok=r['mode_residual']<=.01
            support_ok=r['N0_uN']>1.0 and r['N12_uN']>0.0
            accepted=numerical_ok and slip_ok and fit_ok and support_ok
            result={'angle_deg':float(ang),'slip_sign':s,'direction_consistent':slip_ok,
                    'numerical_ok':numerical_ok,'force_fit_ok':fit_ok,'support_ok':support_ok,'candidate_accepted':accepted,
                    **r,'physics_certified':False}
            rows.append(result)
            print(f'{ang:6.1f} deg dx0={r["x0_shift_um"]:+9.4f} um '
                  f'N0={r["N0_uN"]:+8.3f}uN N12={r["N12_uN"]:+8.3f}uN '
                  f'residual={r["mode_residual"]:.3e} '
                  f'eq={r["eq_gap_um"]:.4f}um gap={r["min_gap_um"]:.4f}um '
                  f'accepted={accepted}')
            if not accepted:
                print('STOP: slip direction, positive normal support, numerical or force-fit screen failed')
                break
            q=qnext; x0=float(pts[0,0]);N=r['N0_uN']*1e-6
    out=Path(__file__).resolve().parent.parent/'results'
    out.mkdir(parents=True,exist_ok=True)
    dest=out/'v15_sliding_mode_trial.csv'
    with dest.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    print('SAVED:',dest)
    print('LIMITATION: constrained mode trial only, not coupled slip/contact complementarity.')

if __name__=='__main__':main()
