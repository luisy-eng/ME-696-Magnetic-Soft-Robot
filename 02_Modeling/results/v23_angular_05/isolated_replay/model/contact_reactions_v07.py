"""ME696 v0.7 — exploratory contact-reaction diagnostic for v0.6.

This is NOT a full contact solver or rolling prediction. It re-solves the
v0.6 fixed-anchor equilibrium along a short angular range and evaluates a
constrained least-squares estimate of reaction forces at near-floor nodes.

Because v0.6 omits gravity and friction from the energy, the results CANNOT
certify contact or Coulomb sticking. Redundant contacts can yield nonunique
reactions. Results should be interpreted as a consistency diagnostic only.
"""
from __future__ import annotations
import argparse
import csv
from dataclasses import replace
from pathlib import Path
import sys
import numpy as np
from scipy.optimize import minimize, lsq_linear
from magnetic_strip import Parameters, applied_field
from free_contact_strip import free_energy, grounded_geometry
from rolling_contact_v06 import Settings, solve_at_angle


def world_nodes(theta, p, tx, tz):
    ds = p.length_m / p.segments
    increments = ds * np.column_stack((np.cos(theta), np.sin(theta)))
    return np.vstack((np.zeros(2), np.cumsum(increments, axis=0))) + np.array([tx, tz])


def free_world_energy(q, p):
    n=p.segments
    theta=q[:n]
    tx,tz=q[n:] * p.length_m  # normalized free translations
    nodes=world_nodes(theta,p,tx,tz)
    ds=p.length_m/n
    elastic=0.5*p.bending_ei/ds*np.sum(np.diff(theta)**2)
    centers=(nodes[:-1]+nodes[1:])/2
    B=applied_field(centers,p,'dipole')
    beta=2*np.pi*(np.arange(n)+0.5)/n+p.beta0_rad
    directions=np.column_stack((np.cos(theta+beta),np.sin(theta+beta)))
    magnetic=-p.magnetization_a_m*p.width_m*p.thickness_m*ds*np.sum(directions*B)
    return float(elastic+magnetic)


def reaction_diagnostic(theta, nodes, p, anchor, tol_um=1., mu=.35):
    """Estimate active normal and anchor-tangential reactions by least squares.

    q consists of n link angles plus horizontal/vertical translation / L.
    Gradient of total elastic+magnetic energy is balanced against selected
    unilateral node reactions, plus a tangential anchor reaction.
    This is a postprocessed linear force fit, NOT an independent equilibrium.
    """
    n=p.segments
    q=np.r_[theta,nodes[0,0]/p.length_m,nodes[0,1]/p.length_m]
    h=2.e-6
    grad=np.empty(n+2)
    for k in range(n+2):
        up=q.copy(); down=q.copy();up[k]+=h;down[k]-=h
        grad[k]=(free_world_energy(up,p)-free_world_energy(down,p))/(2*h)
    gaps=(nodes[:,1]-p.thickness_m/2)*1e6
    active=sorted(set([anchor]+[int(j) for j in np.where(gaps <= tol_um)[0]]))
    # Jacobian of vertical position of node j / L wrt generalized q
    A=[]
    ds=p.length_m/n
    for j in active:
        deriv=np.zeros(n+2)
        deriv[:j]=(ds/p.length_m)*np.cos(theta[:j])
        deriv[n+1]=1.
        A.append(deriv)
    tangent=np.zeros(n+2)
    tangent[:anchor]=-(ds/p.length_m)*np.sin(theta[:anchor])
    tangent[n]=1.
    A.append(tangent)
    A=np.column_stack(A)
    # For g>=0, stationarity: grad(U) - Jg.T*N - Jx.T*T = 0.
    # 1e-8 J normalization is strictly for numerical conditioning.
    scale=1e-8
    rhs=grad/scale
    bounds_low=[0.]*len(active)+[-np.inf]
    bounds_high=[np.inf]*(len(active)+1)
    sol=lsq_linear(A,rhs,bounds=(bounds_low,bounds_high),tol=1e-11,max_iter=400)
    f=sol.x*scale/p.length_m
    normals=np.array(f[:-1])
    tangential=float(f[-1])
    residual=float(np.linalg.norm(A@sol.x-rhs)/max(1.,np.linalg.norm(rhs)))
    total_normal=float(normals.sum())
    ratio=(abs(tangential)/total_normal) if total_normal>1e-18 else float('inf')
    return dict(active=active, gaps_um=gaps, normals_n=normals,
                anchor_t_n=tangential, sum_n_n=total_normal,
                force_ratio=ratio, reaction_fit_residual=residual,
                lsq_success=bool(sol.success),
                tentative_friction_pass=bool(ratio <= mu and residual <= 0.05),
                fit_acceptable=bool(residual <= 0.05),
                # Inconsistent gravity omission, absent other-node tangential forces,
                # and nonunique multipliers invalidate certifying this as friction.
                friction_certified=False)


def solve_sweep(segments=12,step_deg=10.,end_deg=230.,tol_um=1.,mu=.35):
    p=replace(Parameters(segments=segments),young_pa=84500.,
              magnetization_a_m=62000.,magnet_z_m=-.04102)
    s=Settings(steps=int((end_deg-90)/step_deg)+1,contact_tol_um=tol_um)
    pa=replace(p,magnet_angle_rad=np.pi/2)
    starts=[np.full(p.segments,a) for a in (-1.4,-.7,0.,.7,1.4)]
    best=None
    for guess in starts:
        res=minimize(lambda th:1e8*free_energy(th,pa,'dipole',0.),guess,
                     method='L-BFGS-B',options={'maxiter':1300,'ftol':1e-11})
        if best is None or (res.success and not best.success) or (res.success==best.success and res.fun<best.fun):best=res
    if not best.success:
        raise RuntimeError('Initial free-contact optimization failed')
    theta=best.x
    nodes=grounded_geometry(theta,pa,0.)
    anchor=int(np.argmin(nodes[:,1]))
    anchor_x=float(nodes[anchor,0])
    rows=[]
    n_steps=int(round((end_deg-90)/step_deg))+1
    for k in range(n_steps):
        angle=90+k*step_deg
        if k:
            ok, _, res, candidate, nodes, x_ref, _=solve_at_angle(p,np.deg2rad(angle),theta,anchor,anchor_x,s)
            if not ok:
                print(f'STOP: equilibrium solver failed at {angle:.1f} deg: {res.message}')
                break
            theta=candidate
        else: x_ref=0.
        pa=replace(p,magnet_angle_rad=np.deg2rad(angle))
        rr=reaction_diagnostic(theta,nodes,pa,anchor,tol_um,mu)
        groups=[]
        for j in rr['active']:
            if not groups or j != groups[-1][-1]+1: groups.append([j])
            else: groups[-1].append(j)
        row=dict(angle_deg=angle,anchor=anchor,
            contact_nodes=';'.join(map(str,rr['active'])),
            contact_groups='|'.join(f'{g[0]}-{g[-1]}' for g in groups),
            x_reference_mm=x_ref*1e3,
            node6_gap_um=float(rr['gaps_um'][6]) if segments>=6 else float('nan'),
            sum_normal_n=rr['sum_n_n'],anchor_t_n=rr['anchor_t_n'],
            apparent_t_over_n=rr['force_ratio'],
            trial_mu=mu,trial_ratio_below_mu=rr['tentative_friction_pass'],
            fit_relative_residual=rr['reaction_fit_residual'],
            fit_converged=rr['lsq_success'],
            force_fit_acceptable=rr['fit_acceptable'],
            normal_per_contact_n=';'.join(f'{j}:{force:.5e}' for j,force in zip(rr['active'],rr['normals_n'])),
            physical_contact_validated=False)
        rows.append(row)
        print(f'{angle:5.1f} deg  contacts={row["contact_nodes"]:17s} '
              f'groups={row["contact_groups"]:10s} '
              f'residual={row["fit_relative_residual"]:.3e} '
              f'|T|/N={row["apparent_t_over_n"]:.3g} '
              f'fit_ok={row["force_fit_acceptable"]} '
              f'trial<mu={row["trial_ratio_below_mu"]}',flush=True)
        if len(groups)>1:
            print('NOTE: multiple geometry-contact groups; fitted forces are diagnostic only')
    return rows


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--segments',type=int,default=12)
    parser.add_argument('--step-deg',type=float,default=10.)
    parser.add_argument('--end-deg',type=float,default=230.)
    parser.add_argument('--contact-tol-um',type=float,default=1.)
    parser.add_argument('--mu',type=float,default=.35)
    args=parser.parse_args()
    if args.step_deg<=0 or args.end_deg<90 or args.segments<7:parser.error('invalid range or segment count')
    if args.mu<0:parser.error('mu must be nonnegative')
    print('v0.7 REACTION FIT DIAGNOSTIC ONLY — gravity omitted; not certified friction or rolling')
    rows=solve_sweep(args.segments,args.step_deg,args.end_deg,args.contact_tol_um,args.mu)
    out=Path(__file__).resolve().parent.parent/'results'
    out.mkdir(exist_ok=True,parents=True)
    path=out/'v07_reaction_diagnostic.csv'
    with path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader();writer.writerows(rows)
    note=out/'v07_LIMITATIONS.md'
    note.write_text('''# ME696 v0.7 — reaction-fit diagnostic

This script re-solves v0.6 with a fixed material-node anchor and postprocesses a
nonnegative least-squares fit of candidate normal reactions and an unconstrained
anchor tangential reaction. Unlike a true mixed contact solver it DOES NOT
feed reaction forces back into equilibrium or update the contact active set.

Critically: gravity is omitted from the equilibrium energy, friction parameters
are assumed, tangential reactions at secondary contacts are omitted, contact
multipliers may be nonunique, and floor-contact decisions use a node tolerance.
A small force-fit residual or a ratio below nominal mu DOES NOT certify feasible
sticking, validate rolling, or establish reaction-force accuracy. Results are
mechanistic diagnostics only. A future formulation needs gravity, coupled
complementarity/contact modes, finite-thickness geometry, and experimental tests.
''')
    print('SAVED:',path)
    print('SAVED:',note)

if __name__=='__main__':main()
