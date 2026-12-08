"""ME696 v0.6: coupled stick-anchor equilibrium DIAGNOSTIC.

Constrained quasi-static local minimization of magnetoelastic energy. A *single*
material node (the previous ground-contact anchor) stays at a fixed world-space
x AND z during each angular increment; all other nodes must be above the floor.
The horizontal reference coordinate is determined INSIDE the energy evaluation,
not added to a separately optimized shape afterward.

This model deliberately stops when an anchor is no longer a credible sole
contact, when the solver fails, or when a large branch jump occurs. It does NOT
solve friction forces, normal reactions, slip, lift-off, impact, contact transfer,
or valid rolling distance. It is not a full contact complementarity solver.

Run from 02_Modeling/:
  python3 model/rolling_contact_v06.py --segments 12 --steps 37
"""
from __future__ import annotations
import argparse
import csv
from dataclasses import dataclass, replace
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
from magnetic_strip import Parameters
from free_contact_strip import free_energy, grounded_geometry


@dataclass(frozen=True)
class Settings:
    steps: int = 37
    maxiter: int = 1500
    energy_scale: float = 1e8
    contact_tol_um: float = 1.0
    angle_jump_deg: float = 120.0  # flag only; not proof of invalidity
    max_dx_mm: float = 0.5  # conservative diagnostic; NOT a physical speed bound
    x_window_mm: float = 10.0
    constraint_tol_um: float = 0.05
    stop_on_multiple_contacts: bool = True


def local_nodes(theta, p):
    """Untranslated nodes, locally grounded by lowest-node shift."""
    return grounded_geometry(theta, p, 0.)


def stick_geometry(theta, p, anchor, anchor_world_x_m):
    """All nodes with chosen material node at (anchor_world_x, thickness/2).

    Returns (nodes, horizontal reference offset in m). Unlike v0.5, x depends
    on theta while the magnetoelastic energy is being minimized.
    """
    raw = local_nodes(theta, p)
    x_offset = float(anchor_world_x_m - raw[anchor, 0])
    nodes = raw.copy()
    nodes[:, 0] += x_offset
    # Move to force the *anchored* material node to contact the floor.
    nodes[:, 1] += p.thickness_m / 2 - raw[anchor, 1]
    return nodes, x_offset


def constrained_energy(theta, p, anchor, anchor_world_x_m):
    """Same bend+magnetic energy as free_contact_strip, at anchored geometry.

    Cannot call free_energy(theta,p,x) directly, because that grounds the
    *lowest* node independently rather than the selected material anchor.
    """
    nodes, _ = stick_geometry(theta, p, anchor, anchor_world_x_m)
    ds = p.length_m / p.segments
    elastic = 0.5 * (p.bending_ei / ds) * float(np.sum(np.diff(theta) ** 2))
    centers = (nodes[1:] + nodes[:-1]) / 2
    from magnetic_strip import applied_field
    B = applied_field(centers, p, 'dipole')
    s = (np.arange(p.segments) + 0.5) * ds
    beta = 2 * np.pi * s / p.length_m + p.beta0_rad
    magdir = np.column_stack((np.cos(theta + beta), np.sin(theta + beta)))
    magnetic = -p.magnetization_a_m * p.width_m * p.thickness_m * ds * float(np.sum(magdir * B))
    return elastic + magnetic


def floor_gaps(theta, p, anchor, anchor_world_x_m):
    nodes, _ = stick_geometry(theta, p, anchor, anchor_world_x_m)
    return nodes[:, 1] - p.thickness_m / 2


def solve_at_angle(p, angle_rad, prev_theta, anchor, anchor_world_x_m, s):
    pa = replace(p, magnet_angle_rad=float(angle_rad))
    # L-BFGS-B from v0.5 had no active nonpenetration constraints. SLSQP
    # keeps all node floor gaps >= 0 while optimizing shape and implied x.
    constraint = {'type': 'ineq', 'fun': lambda th: floor_gaps(th, pa, anchor, anchor_world_x_m) * 1e3}
    starts = [prev_theta.copy(), prev_theta.copy() + 0.04, prev_theta.copy() - 0.04]
    sols = []
    for start in starts:
        res = minimize(lambda th: s.energy_scale * constrained_energy(th, pa, anchor, anchor_world_x_m),
                       start, method='SLSQP', constraints=[constraint],
                       options={'maxiter': s.maxiter, 'ftol': 2e-9, 'disp': False})
        theta = np.asarray(res.x, float)
        nodes, x_m = stick_geometry(theta, pa, anchor, anchor_world_x_m)
        gap_min_um = float(np.min(nodes[:, 1] - pa.thickness_m / 2) * 1e6)
        admissible = bool(res.success and np.isfinite(res.fun) and gap_min_um >= -s.constraint_tol_um)
        sols.append((admissible, float(res.fun), res, theta, nodes, x_m, gap_min_um))
    sols.sort(key=lambda t: (not t[0], t[1]))
    return sols[0]


def run(p, s):
    if p.segments < 3 or s.steps < 3: raise ValueError('Need at least 3 segments/angles')
    angles = np.linspace(np.pi / 2, 5 * np.pi / 2, s.steps)
    # Start from settled 90-degree free-contact shape. At the initial angle,
    # choose a best local equilibrium at x=0, then anchor its lowest node.
    from scipy.optimize import minimize as unminimize
    pa0 = replace(p, magnet_angle_rad=float(angles[0]))
    starts = [np.full(p.segments, a) for a in (-1.4, -0.7, 0.0, 0.7, 1.4)]
    best = None
    for init in starts:
        rr = unminimize(lambda th: s.energy_scale * free_energy(th, pa0, 'dipole', 0.),
                        init, method='L-BFGS-B', options={'maxiter': 1300, 'ftol': 1e-11})
        if best is None or (rr.success and not best.success) or (rr.success == best.success and rr.fun < best.fun):
            best = rr
    theta = np.asarray(best.x, float)
    initial_nodes = grounded_geometry(theta, pa0, 0.)
    anchor = int(np.argmin(initial_nodes[:, 1]))
    anchor_world_x = float(initial_nodes[anchor, 0])
    first_com = float(np.mean((initial_nodes[:-1, 0] + initial_nodes[1:, 0]) / 2))
    rows, shapes = [], []
    prev_x = 0.
    for k, ang in enumerate(angles):
        if k == 0:
            nodes = initial_nodes
            x_m = 0.
            status = 'initial'
            success = bool(best.success)
            message = str(best.message)
            gap_um = float(np.min(nodes[:, 1]-p.thickness_m/2)*1e6)
            energy = free_energy(theta, pa0, 'dipole', 0.)
        else:
            ok, scaledE, res, trial_theta, nodes, x_m, gap_um = solve_at_angle(p, ang, theta, anchor, anchor_world_x, s)
            success = bool(ok)
            message = str(res.message)
            energy = constrained_energy(trial_theta, replace(p, magnet_angle_rad=float(ang)), anchor, anchor_world_x)
        gaps = (nodes[:, 1] - p.thickness_m/2)*1e6
        if abs(np.degrees(ang) - 220.0) < 0.01:
            print("\n=== NODE FLOOR GAPS AT 220 DEGREES ===")
            for j, gap in enumerate(gaps):
                print(f"Node {j:2d}: {gap:+.6f} um")
            print(f"Contact tolerance: {s.contact_tol_um:.3f} um")
            print("======================================\n")

        contacts = [int(j) for j in np.where(gaps <= s.contact_tol_um)[0]]
        competing = [j for j in contacts if j != anchor]
        # Group consecutive touching nodes into connected contact regions.
        contact_groups = []
        for j in sorted(contacts):
            if not contact_groups or j > contact_groups[-1][-1] + 1:
                contact_groups.append([j])
            else:
                contact_groups[-1].append(j)

        # Only a disconnected group is treated as a separate region.
        nonlocal_contacts = [
            j for group in contact_groups
            if anchor not in group
            for j in group
        ]
        dx_mm = float((x_m-prev_x)*1e3)
        com_x = float(np.mean((nodes[1:,0] + nodes[:-1,0])/2))
        row = {
            'step': k, 'angle_deg': float(np.degrees(ang)),
            'anchor_node':anchor,'contact_nodes':';'.join(map(str,contacts)),
            'x_reference_mm':float(x_m*1e3), 'delta_x_mm':dx_mm,
            'com_displacement_mm':(com_x-first_com)*1e3,
            'anchor_world_x_mm':anchor_world_x*1e3,
            'anchor_x_residual_um':float((nodes[anchor,0]-anchor_world_x)*1e6),
            'anchor_floor_gap_um':float(gaps[anchor]),
            'min_floor_gap_um':float(np.min(gaps)),
            'energy_j':float(energy), 'solver_success':success,
            'competing_contacts':';'.join(map(str,competing)),
            'nonlocal_contacts':';'.join(map(str,nonlocal_contacts)),
            'large_increment':bool(abs(dx_mm)>s.max_dx_mm),
            'outside_window':bool(abs(x_m*1e3)>s.x_window_mm),
            'status':'initial' if k==0 else 'candidate_stick',
            'solver_message':message,
        }
        if not success: row['status']='FAILED_SOLVER'
        elif nonlocal_contacts and s.stop_on_multiple_contacts: row['status']='SEPARATE_CONTACT_REGION_UNRESOLVED'
        elif abs(dx_mm)>s.max_dx_mm: row['status']='LARGE_JUMP_REVIEW'
        elif row['outside_window']: row['status']='OUTSIDE_DIAGNOSTIC_WINDOW'
        rows.append(row)
        shapes.append(nodes)
        print(f'{k:02d}/{s.steps-1:02d} angle={row["angle_deg"]:6.1f} '
              f'x={row["x_reference_mm"]:+.3f}mm dx={dx_mm:+.3f}mm '
              f'anchor={anchor} contacts={row["contact_nodes"]} '
              f'floor={row["min_floor_gap_um"]:+.3f}um {row["status"]}',flush=True)
        if k>0 and row['status'] not in ('candidate_stick',):
            print('STOPPED: do not extrapolate through an unresolved contact or equilibrium event.')
            break
        if k>0:
            theta=trial_theta
            prev_x=x_m
    return rows, shapes


def save(rows, shapes, p, s):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out = Path(__file__).resolve().parent.parent / 'results'
    out.mkdir(exist_ok=True, parents=True)
    with (out/'v06_contact_sweep.csv').open('w',newline='') as fh:
        writer=csv.DictWriter(fh,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    angles=[r['angle_deg'] for r in rows]
    fig, ax=plt.subplots(figsize=(9,4.6))
    ax.plot(angles,[r['x_reference_mm'] for r in rows],'-o',ms=3,label='Contact-constrained candidate x')
    ax.plot(angles,[r['com_displacement_mm'] for r in rows],'--',label='COM displacement')
    bad=[r for r in rows if r['status'] not in ('initial','candidate_stick')]
    for r in bad: ax.axvline(r['angle_deg'],color='tab:red',ls='--',lw=1.2,label='Unresolved event')
    ax.set(xlabel='Magnet angle (degrees)',ylabel='Displacement (mm)',
           title='v0.6: coupled stick-anchor equilibrium (NOT verified rolling)')
    ax.grid(alpha=.25); ax.legend(); fig.tight_layout()
    fig.savefig(out/'v06_contact_sweep.png',dpi=175); plt.close(fig)
    fig, ax=plt.subplots(figsize=(8,4.5))
    for idx in np.unique(np.linspace(0,len(rows)-1,min(6,len(rows))).astype(int)):
        xy=shapes[idx]*1e3
        ax.plot(xy[:,0],xy[:,1],'-o',ms=2,label=f'{angles[idx]:.1f}°')
    ax.axhline(0,color='black',lw=1.2)
    ax.set_aspect('equal',adjustable='datalim');ax.grid(alpha=.2)
    ax.set(xlabel='x (mm)',ylabel='z (mm)',title='v0.6 admissible shapes up to first flagged event')
    ax.legend(fontsize=8);fig.tight_layout()
    fig.savefig(out/'v06_contact_shapes.png',dpi=175);plt.close(fig)
    summary=(f'# ME696 v0.6 — coupled sticking-contact diagnostic\n\n'
             f'Mesh: {p.segments} segments. Requested angles: {s.steps}. Solved: {len(rows)}.\n\n'
             f'First status requiring intervention: {rows[-1]["status"]}.\n'
             f'Last evaluated angle: {rows[-1]["angle_deg"]:.1f} degrees.\n'
             f'Last candidate x: {rows[-1]["x_reference_mm"]:+.5f} mm — NOT rolling displacement.\n\n'
             'One material node is fixed horizontally and vertically while theta is minimized.\n'
             'All nodes are constrained to remain above the floor. Thus the full magnetic\n'
             'field is evaluated at the geometry resulting from the stick constraint.\n'
             'The model stops on separate (non-neighbor) contacts or anomalous jumps rather than\n'
             'inventing a contact-transfer path. Adjacent simultaneous contacts can\n'
             'remain, but their reaction forces are not solved. A node-based floor rule does not\n'
             'enforce finite-thickness corner contact or self-intersection exclusion.\n'
             'There is no contact-force / friction-feasibility calculation, inertia,\n'
             'rate dependence, slip, or full continuous rolling. The horizontal state\n'
             'depends on the chosen initial anchor and locally selected equilibrium.\n'
             'No experiment-derived rolling distance can be claimed.\n')
    (out/'v06_LIMITATIONS.md').write_text(summary)
    for name in ('v06_contact_sweep.csv','v06_contact_sweep.png','v06_contact_shapes.png','v06_LIMITATIONS.md'):
        print('SAVED:',out/name)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--segments',type=int,default=12)
    parser.add_argument('--steps',type=int,default=37)
    parser.add_argument('--contact-tol-um',type=float,default=1.0)
    parser.add_argument('--max-dx-mm',type=float,default=0.5)
    args=parser.parse_args()
    p=replace(Parameters(segments=args.segments),young_pa=84_500.,
              magnetization_a_m=62_000.,magnet_z_m=-0.04102)
    s=Settings(steps=args.steps,contact_tol_um=args.contact_tol_um,max_dx_mm=args.max_dx_mm)
    print('ME696 v0.6 | COUPLED stick-anchor constrained equilibrium; not rolling dynamics')
    rows, shapes=run(p,s)
    save(rows,shapes,p,s)


if __name__=='__main__': main()
