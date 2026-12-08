"""ME696 v0.11 — Coulomb force-cone feasibility audit on a prescribed v0.10 branch.

This is a postprocessed, instantaneous force feasibility test, NOT a coupled
stick/slip solver. Node-wise Coulomb cones are represented by nonnegative ray
coefficients and fitted against the full-coordinate energy gradient.
Requires the corrected contact_equilibrium_v08.py (anchor constraint excluded).
"""
from __future__ import annotations
import argparse
import csv
from dataclasses import replace
from pathlib import Path
import numpy as np
from scipy.optimize import nnls
from magnetic_strip import Parameters
from contact_equilibrium_v08 import (
    ENERGY_SCALE, world_nodes, total_energy, finite_difference,
    initial_configuration, solve_angle, reaction_audit,
)


def cone_audit(theta, nodes, p, anchor, density, mu, contact_tol_um):
    """Fit contact forces N>=0, -mu*N<=T<=mu*N at *each* near-floor node."""
    n = p.segments
    L = p.length_m
    ds = L / n
    q = np.r_[theta, nodes[0] / L]

    def energy(v):
        pts = world_nodes(v[:n], p, v[n] * L, v[n + 1] * L)
        return ENERGY_SCALE * total_energy(v[:n], p, pts, density)

    grad = finite_difference(energy, q)
    gaps = (nodes[:, 1] - p.thickness_m / 2) * 1e6
    active = sorted(set([anchor] + [int(j) for j in np.where(gaps <= contact_tol_um)[0]]))

    def jx(j):
        a = np.zeros(n + 2)
        a[:j] = -(ds / L) * np.sin(theta[:j])
        a[n] = 1.
        return a

    def jz(j):
        a = np.zeros(n + 2)
        a[:j] = (ds / L) * np.cos(theta[:j])
        a[n + 1] = 1.
        return a

    # Each contact force can be expressed as:
    # N = a+b, T = mu*(a-b), with a>=0 and b>=0.
    # This represents the entire planar Coulomb cone, not merely its edges.
    rays = []
    for j in active:
        rays.extend((jz(j) + mu * jx(j), jz(j) - mu * jx(j)))
    A = np.column_stack(rays)
    # Nonnegative least squares enforces the per-contact friction constraints.
    weights, _ = nnls(A, grad, maxiter=10000)
    fitted = A @ weights
    relres = float(np.linalg.norm(grad - fitted) / max(np.linalg.norm(grad), 1e-10))
    normal = (weights[0::2] + weights[1::2]) / (ENERGY_SCALE * L)
    tangent = mu * (weights[0::2] - weights[1::2]) / (ENERGY_SCALE * L)
    physical_forces = {j: (float(N), float(T)) for j, N, T in zip(active, normal, tangent)}
    return {
        'active': active, 'gaps_um': gaps, 'normal': normal, 'tangent': tangent,
        'forces': physical_forces, 'residual': relres,
        'total_normal_n': float(np.sum(normal)),
        'total_tangent_n': float(np.sum(tangent)),
        'net_ratio': float(abs(np.sum(tangent)) / np.sum(normal)) if np.sum(normal) > 0 else float('inf'),
    }


def run(args):
    if args.segments != 12:
        raise ValueError('This benchmark is validated only for the 12-segment reference case')
    if args.mu < 0 or args.density <= 0 or args.step_deg <= 0 or args.contact_tol_um < 0:
        raise ValueError('Invalid settings')
    p = replace(Parameters(segments=args.segments), young_pa=84500.,
                magnetization_a_m=62000., magnet_z_m=-.04102)
    p0 = replace(p, magnet_angle_rad=np.deg2rad(90.))
    theta, anchor, anchor_x = initial_configuration(p0)
    if anchor != 8:
        raise RuntimeError(f'Expected initial anchor 8, got {anchor}')

    # Solve the old-anchor branch to the previously measured event.
    for angle in np.arange(90., 102., 1.):
        pa = replace(p, magnet_angle_rad=np.deg2rad(angle))
        res, nodes, _, _, gap = solve_angle(pa, theta, anchor, anchor_x, args.density, args.maxiter)
        if not res.success or gap < -args.gap_tol_um:
            raise RuntimeError(f'Old-anchor solve failed at {angle:g} deg')
        theta = res.x.copy()
    transfer = args.transfer_deg
    pa = replace(p, magnet_angle_rad=np.deg2rad(transfer))
    res, nodes, _, _, gap = solve_angle(pa, theta, anchor, anchor_x, args.density, args.maxiter)
    if not res.success or gap < -args.gap_tol_um:
        raise RuntimeError('Transfer-angle solve failed')
    theta = res.x.copy()
    if abs((nodes[7, 1] - p.thickness_m / 2) * 1e6) > args.transfer_tol_um:
        raise RuntimeError('Node 7 is not on the floor at the assumed transfer; cannot set new anchor')
    anchor = 7
    anchor_x = float(nodes[anchor, 0])
    print('v0.11 MULTI-CONTACT COULOMB CONE FIT — force feasibility only, NOT rolling')
    print(f'Assumed anchor transfer: 8->7 at {transfer:.6f} deg; mu={args.mu:g}')
    rows = []
    # Continuation from the old-branch geometry, with anchor=7.
    for angle in np.arange(np.ceil(transfer), args.end_deg + 1.e-7, args.step_deg):
        pa = replace(p, magnet_angle_rad=np.deg2rad(float(angle)))
        res, nodes, _, _, gap = solve_angle(pa, theta, anchor, anchor_x, args.density, args.maxiter)
        if not res.success or gap < -args.gap_tol_um:
            print(f'STOP {angle:g} deg: equilibrium or floor feasibility failed')
            break
        theta = res.x.copy()
        old = reaction_audit(theta, nodes, pa, anchor, args.density, args.contact_tol_um, args.mu)
        trial = cone_audit(theta, nodes, pa, anchor, args.density, args.mu, args.contact_tol_um)
        g6 = float(trial['gaps_um'][6])
        forces = trial['forces']
        n6, t6 = forces.get(6, (0., 0.))
        n7, t7 = forces.get(7, (0., 0.))
        row = dict(
            angle_deg=float(angle), anchor=anchor, active_contacts=';'.join(map(str,trial['active'])),
            node6_gap_um=g6, min_gap_um=gap, baseline_anchor_only_kkt=old['reaction_residual'],
            multicontact_cone_residual=trial['residual'], residual_threshold=args.residual_tol,
            force_feasible_under_assumed_mu=bool(trial['residual'] <= args.residual_tol),
            n6_uN=n6*1e6, t6_uN=t6*1e6, n7_uN=n7*1e6, t7_uN=t7*1e6,
            total_n_uN=trial['total_normal_n']*1e6, total_t_uN=trial['total_tangent_n']*1e6,
            net_t_over_n=trial['net_ratio'],
            contact_forces=';'.join(f'{j}:N={N*1e6:.6g}uN,T={T*1e6:.6g}uN' for j,(N,T) in forces.items()),
            contact_kinematics_certified=False, physical_rolling_certified=False,
        )
        rows.append(row)
        if angle >= args.print_from_deg:
            print(f'{angle:6.1f} deg contacts={row["active_contacts"]:7s} '
                  f'gap6={g6:+8.3f}um '
                  f'oldKKT={old["reaction_residual"]:.3e} coneKKT={trial["residual"]:.3e} '
                  f'N6={n6*1e6:7.2f} T6={t6*1e6:+7.2f} '
                  f'N7={n7*1e6:7.2f} T7={t7*1e6:+7.2f} '
                  f'feasible={row["force_feasible_under_assumed_mu"]}')
    out = Path(__file__).resolve().parent.parent / 'results'
    out.mkdir(exist_ok=True,parents=True)
    file = out / 'v11_multicontact_friction.csv'
    if rows:
        with file.open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    print('SAVED:',file)
    print('CAUTION: multiple sticking contacts are NOT kinematically enforced; '
          'force-feasible does not certify sticking, sliding or rolling.')
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--segments',type=int,default=12)
    parser.add_argument('--density',type=float,default=1800.)
    parser.add_argument('--mu',type=float,default=.35)
    parser.add_argument('--contact-tol-um',type=float,default=.25)
    parser.add_argument('--transfer-deg',type=float,default=101.808594)
    parser.add_argument('--transfer-tol-um',type=float,default=.05)
    parser.add_argument('--end-deg',type=float,default=145.)
    parser.add_argument('--step-deg',type=float,default=.5)
    parser.add_argument('--print-from-deg',type=float,default=138.)
    parser.add_argument('--residual-tol',type=float,default=.01)
    parser.add_argument('--gap-tol-um',type=float,default=.05)
    parser.add_argument('--maxiter',type=int,default=1500)
    args=parser.parse_args()
    run(args)


if __name__=='__main__':
    main()
