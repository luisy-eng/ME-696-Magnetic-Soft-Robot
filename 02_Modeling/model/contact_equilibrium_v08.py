"""ME696 v0.8 — gravity-aware anchored-contact equilibrium benchmark.

A quasistatic single-anchor constrained minimization, with a KKT reaction
consistency audit. This is NOT a rolling simulation, contact transfer solver,
or a certified Coulomb-friction solution.

Run: python3 model/contact_equilibrium_v08.py --angles 90 100 110
"""
from __future__ import annotations
import argparse
import csv
from dataclasses import replace
from pathlib import Path
import numpy as np
from scipy.optimize import minimize, lsq_linear
from magnetic_strip import Parameters, applied_field
from free_contact_strip import grounded_geometry, free_energy

G = 9.80665
ENERGY_SCALE = 1e8


def world_nodes(theta, p, tx, tz):
    ds = p.length_m / p.segments
    delta = ds * np.column_stack([np.cos(theta), np.sin(theta)])
    return np.vstack([np.zeros((1, 2)), np.cumsum(delta, axis=0)]) + [tx, tz]


def anchored_nodes(theta, p, anchor, world_anchor_x):
    raw = world_nodes(theta, p, 0., 0.)
    tx = world_anchor_x - raw[anchor, 0]
    tz = p.thickness_m / 2 - raw[anchor, 1]
    return raw + [tx, tz], float(tx), float(tz)


def total_energy(theta, p, nodes, density):
    ds = p.length_m / p.segments
    elastic = p.bending_ei / (2 * ds) * np.sum(np.diff(theta)**2)
    centers = 0.5 * (nodes[:-1] + nodes[1:])
    beta = 2 * np.pi * (np.arange(p.segments) + .5) / p.segments + p.beta0_rad
    dirs = np.column_stack([np.cos(theta + beta), np.sin(theta + beta)])
    magnetic = -p.magnetization_a_m * p.width_m * p.thickness_m * ds * np.sum(dirs * applied_field(centers, p, 'dipole'))
    grav = density * p.width_m * p.thickness_m * ds * G * np.sum(centers[:, 1])
    return float(elastic + magnetic + grav)


def finite_difference(fun, x, h=2e-6):
    out = np.zeros_like(x, dtype=float)
    for i in range(len(x)):
        xp=x.copy(); xm=x.copy(); xp[i]+=h; xm[i]-=h
        out[i]=(fun(xp)-fun(xm))/(2*h)
    return out


def reaction_audit(theta, nodes, p, anchor, density, contact_tol_um, mu):
    """Solve full-coordinate KKT force audit; not a coupled Coulomb solver."""
    n = p.segments; L=p.length_m; ds=L/n
    q = np.r_[theta, nodes[0]/L]
    def full_energy(v):
        pts=world_nodes(v[:n],p,v[n]*L,v[n+1]*L)
        return ENERGY_SCALE*total_energy(v[:n],p,pts,density)
    grad=finite_difference(full_energy,q)
    gaps=(nodes[:,1]-p.thickness_m/2)*1e6
    active=[i for i in range(n+1) if i!=anchor and gaps[i]<=contact_tol_um]
    def jac_x(j):
        a=np.zeros(n+2); a[:j]=-(ds/L)*np.sin(theta[:j]); a[n]=1.
        return a
    def jac_z(j):
        a=np.zeros(n+2); a[:j]=(ds/L)*np.cos(theta[:j]); a[n+1]=1.
        return a
    # Force magnitudes use physical newtons; equality anchor X tangential is unrestricted,
    # the anchor Z reaction and all additional normals must be nonnegative.
    cols=[jac_x(anchor), jac_z(anchor)]+[jac_z(j) for j in active]
    A=np.column_stack(cols)
    low=np.r_[-np.inf, np.zeros(1+len(active))]
    high=np.full(2+len(active),np.inf)
    fit=lsq_linear(A,grad,bounds=(low,high),tol=1e-12,max_iter=300)
    residual=float(np.linalg.norm(A@fit.x-grad)/max(np.linalg.norm(grad),1e-10))
    forces=fit.x * (1/ENERGY_SCALE)/L
    tangent=float(forces[0]); normal=float(np.sum(forces[1:]))
    ratio=abs(tangent)/normal if normal>1e-18 else float('inf')
    return dict(active_nodes=active, min_gap_um=float(np.min(gaps)),
                anchor_normal_n=float(forces[1]), sum_normal_n=normal,
                anchor_tangent_n=tangent, t_over_n=ratio,
                reaction_residual=residual, friction_trial_possible=bool(ratio <= mu),
                fit_success=bool(fit.success))


def initial_configuration(p):
    seeds=(-1.4,-.7,0.,.7,1.4)
    best=None
    for seed in seeds:
        res=minimize(lambda th: ENERGY_SCALE*free_energy(th,p,'dipole',0.),
                     np.full(p.segments,seed),method='L-BFGS-B',
                     options={'maxiter':1300,'ftol':1e-11})
        if best is None or (res.success and not best.success) or (res.success==best.success and res.fun < best.fun):
            best=res
    if not best.success: raise RuntimeError('Initial magnetoelastic shape solve failed')
    nodes=grounded_geometry(best.x,p,0.)
    anchor=int(np.argmin(nodes[:,1]))
    return best.x.copy(),anchor,float(nodes[anchor,0])


def solve_angle(p,theta0,anchor,anchor_x,density,maxiter):
    def fun(th):
        nodes,_,_=anchored_nodes(th,p,anchor,anchor_x)
        return ENERGY_SCALE*total_energy(th,p,nodes,density)
    def floor(th):
        nodes,_,_=anchored_nodes(th,p,anchor,anchor_x)
        # The anchor already has an exactly prescribed floor position.
        # Exclude its identically-zero inequality from SLSQP.
        # Express all remaining gaps in micrometers.
        return np.delete(
            (nodes[:,1] - p.thickness_m/2)*1e6,
            anchor
        )
    cons={'type':'ineq','fun':floor}
    candidates=[]
    for shift in (0.,.02,-.02):
        res=minimize(fun,theta0+shift,method='SLSQP',constraints=[cons],
                     options={'maxiter':maxiter,'ftol':2e-9})
        nodes,tx,tz=anchored_nodes(res.x,p,anchor,anchor_x)
        min_gap_um=float(np.min((nodes[:,1]-p.thickness_m/2))*1e6)
        good=bool(res.success and min_gap_um>=-0.05)
        candidates.append((not good,res.fun,res,nodes,tx,tz,min_gap_um))
    _,_,res,nodes,tx,tz,min_gap_um=min(candidates,key=lambda x:(x[0],x[1]))
    return res,nodes,tx,tz,min_gap_um


def run(angles,density,mu,contact_tol_um,segments,maxiter):
    if min(angles)<0 or segments<4 or density<=0 or mu<0 or contact_tol_um<0: raise ValueError('Invalid settings')
    p=replace(Parameters(segments=segments),young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
    p0=replace(p,magnet_angle_rad=np.deg2rad(angles[0]))
    theta,anchor,anchor_x=initial_configuration(p0)
    print(f'v0.8 | gravity-aware anchored equilibrium; anchor={anchor}; NOT rolling dynamics')
    rows=[]
    for ang in angles:
        pa=replace(p,magnet_angle_rad=np.deg2rad(ang))
        res,nodes,tx,tz,gap=solve_angle(pa,theta,anchor,anchor_x,density,maxiter)
        rr=reaction_audit(res.x,nodes,pa,anchor,density,contact_tol_um,mu)
        acceptable=bool(res.success and gap>=-0.05)
        # No friction certification if forces fail to balance or there is
        # more than one active support patch.
        row=dict(angle_deg=ang,anchor=anchor,solver_success=acceptable,
                 x_reference_mm=tx*1000,energy_j=total_energy(res.x,pa,nodes,density),
                 min_floor_gap_um=gap,active_other_nodes=';'.join(map(str,rr['active_nodes'])),
                 anchor_normal_n=rr['anchor_normal_n'],sum_normal_n=rr['sum_normal_n'],
                 tangent_n=rr['anchor_tangent_n'],apparent_t_over_n=rr['t_over_n'],
                 kkt_relative_residual=rr['reaction_residual'],
                 force_fit_success=rr['fit_success'],friction_trial_possible=rr['friction_trial_possible'],
                 physically_certified=False)
        rows.append(row)
        print(f'{ang:6.1f}° solved={acceptable} x={tx*1000:+.4f} mm '
              f'gmin={gap:+.3e} um N={rr["sum_normal_n"]:.3e} N '
              f'KKTres={rr["reaction_residual"]:.3e} trial(T/N<mu)={rr["friction_trial_possible"]}')
        if not acceptable:
            print('STOP: optimization or nonpenetration failed')
            break
        theta=res.x.copy()
    out=Path(__file__).resolve().parent.parent/'results';out.mkdir(exist_ok=True,parents=True)
    csv_path=out/'v08_single_anchor_benchmark.csv'
    with csv_path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys()); writer.writeheader(); writer.writerows(rows)
    (out/'v08_LIMITATIONS.md').write_text('''# v0.8 — anchored contact force audit\n\nThis is a gravity-aware, quasi-static **fixed-anchor** equilibrium\nwith node nonpenetration constraints. Contact reactions are reconstructed\nfrom the solved constrained optimization using the full-coordinate KKT equations.\nIt is **not** a mixed complementarity/friction contact solver.\n\nNo contact transfer, slip dynamics, calibrated friction, finite-thickness\ncollision geometry, or experimental displacement validation. The friction\nratio is illustrative and cannot certify Coulomb sticking, especially if\nKKT residuals are large or secondary contacts require tangential reactions.\nDensity and mu are assumed. Do not report x as rolling distance.\n''')
    print('SAVED:',csv_path)
    return rows


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--angles',type=float,nargs='+',default=[90.,100.,110.])
    parser.add_argument('--density',type=float,default=1800.)
    parser.add_argument('--mu',type=float,default=.35)
    parser.add_argument('--contact-tol-um',type=float,default=.25)
    parser.add_argument('--segments',type=int,default=12)
    parser.add_argument('--maxiter',type=int,default=1500)
    args=parser.parse_args()
    run(args.angles,args.density,args.mu,args.contact_tol_um,args.segments,args.maxiter)

if __name__=='__main__': main()
