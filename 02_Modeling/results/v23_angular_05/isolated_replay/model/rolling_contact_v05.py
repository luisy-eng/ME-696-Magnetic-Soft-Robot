"""ME696 v0.5 contact-point kinematics DIAGNOSTIC (not validated rolling).

Runs magnet-angle-dependent, local, quasi-static shape solutions at fixed x,
then translates the new shape to preserve the horizontal coordinate of a
candidate contact *material node*. Contact switching and solver failures are
explicitly flagged: during switching the step is NOT a demonstrated no-slip
roll. Neither contact forces nor static friction feasibility are computed.

This sequential split is not a self-consistent full equilibrium solve after
translation; results are a kinematic thought experiment, not a travel prediction.
Run from 02_Modeling/: python3 model/rolling_contact_v05.py --steps 37
"""
from __future__ import annotations
import argparse
import csv
from dataclasses import dataclass, replace
from pathlib import Path
import sys
import numpy as np
from scipy.optimize import minimize
from magnetic_strip import Parameters
from free_contact_strip import grounded_geometry, free_energy

@dataclass(frozen=True)
class Settings:
    steps: int = 37
    maxiter: int = 700
    scale: float = 1e8
    contact_tol_um: float = 1.0
    max_increment_mm: float = 0.5  # diagnostics only, NOT a physical threshold
    max_x_mm: float = 10.0


def unshifted_nodes(theta, p):
    return grounded_geometry(theta, p, 0.0)


def contact_candidates(nodes, p, tol_um):
    z0 = float(np.min(nodes[:, 1]))
    return [int(i) for i in np.flatnonzero(nodes[:, 1] <= z0 + tol_um*1e-6 + 1e-12)]


def track_contact_translation(old_nodes, new_local_nodes, anchor):
    """Keep the SAME MATERIAL NODE's horizontal coordinate fixed in a step.

    Only call for a persistent contact anchor. This is a discrete constraint,
    not rolling arclength integration or a friction test.
    """
    return float(old_nodes[anchor, 0] - new_local_nodes[anchor, 0])


def fixed_x_shape(p, angle_rad, theta_prev, x_m, s):
    pa = replace(p, magnet_angle_rad=float(angle_rad))
    candidates = [theta_prev, theta_prev + 0.12, theta_prev - 0.12]
    # Continuation preferred on ties; successful solutions have priority.
    best = None
    for t in candidates:
        res = minimize(lambda a: s.scale*free_energy(a, pa, 'dipole', x_m),
                       np.asarray(t, dtype=float), method='L-BFGS-B',
                       options={'maxiter': s.maxiter, 'ftol': 1e-11, 'gtol': 5e-6})
        if best is None or (res.success and not best.success) or (res.success == best.success and res.fun < best.fun):
            best = res
    return np.asarray(best.x), bool(best.success), str(best.message)


def run(p, s):
    if s.steps < 3 or p.segments < 3: raise ValueError('Need >= 3 steps and segments')
    if s.contact_tol_um < 0 or s.max_x_mm <= 0: raise ValueError('Invalid diagnostics settings')
    angles = np.linspace(np.pi/2, 5*np.pi/2, s.steps)
    theta = np.zeros(p.segments)
    x_m = 0.0
    rows, shapes = [], []
    old_nodes, old_contact, old_anchor = None, None, None
    initial_com = None
    for k, a in enumerate(angles):
        new_theta, success, message = fixed_x_shape(p, a, theta, x_m, s)
        local = unshifted_nodes(new_theta, p)
        candidates = contact_candidates(local, p, s.contact_tol_um)
        primary = min(candidates, key=lambda j: (local[j, 1], j))
        if old_nodes is None:
            new_x_m = x_m
            switch = False
            contact = primary
            status = 'initial'
            slip_residual_mm = 0.0
        else:
            # A material point can be constrained to stick over a step only if it
            # is in contact in BOTH end configurations. Other steps are UNRESOLVED.
            if old_anchor in candidates:
                contact = old_anchor
                new_x_m = track_contact_translation(old_nodes, local, contact)
                status = 'candidate_persistent_stick'
                switch = False
                slip_residual_mm = float(1e3*(new_x_m + local[contact,0] - old_nodes[contact,0]))
            else:
                contact = primary
                # No kinematically valid transfer can be established at this
                # finite angle step; freeze x and mark the step indeterminate.
                new_x_m = x_m
                switch = True
                status = 'contact_switch_UNRESOLVED'
                slip_residual_mm = float('nan')
        nodes = grounded_geometry(new_theta, p, new_x_m)
        com_mm = float(500*(nodes[:-1, 0]+nodes[1:, 0]).mean())
        if initial_com is None: initial_com = com_mm
        dx = 1e3*(new_x_m-x_m)
        big_step = bool(abs(dx) > s.max_increment_mm)
        out_window = bool(abs(new_x_m)*1e3 > s.max_x_mm)
        pa = replace(p, magnet_angle_rad=float(a))
        # Shape was solved at *previous* x, so post-translation energy is
        # diagnostic only and the translated geometry is not re-equilibrated.
        rows.append(dict(step=k, angle_deg=round(float(np.degrees(a)),6),
                         x_reference_mm=1e3*new_x_m,
                         delta_x_mm=dx, com_displacement_mm=com_mm-initial_com,
                         contact_node=contact, candidate_contacts=';'.join(map(str,candidates)),
                         contact_status=status, contact_switched=switch,
                         stick_residual_mm=slip_residual_mm,
                         solver_success=success, large_increment=big_step,
                         out_of_window=out_window,
                         min_material_gap_mm=1000*(nodes[:,1].min()-p.thickness_m/2),
                         post_shift_energy_j=free_energy(new_theta,pa,'dipole',new_x_m)))
        shapes.append(nodes)
        print(f'{k:02d}/{s.steps-1:02d} angle={np.degrees(a):6.1f} '
              f'x={new_x_m*1e3:+.3f}mm dx={dx:+.3f}mm '
              f'contact={contact} {status} ok={success}',flush=True)
        theta, x_m, old_nodes, old_contact, old_anchor = new_theta, new_x_m, nodes, candidates, contact
    return rows, shapes


def save(rows, shapes, p, s):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    root = Path(__file__).resolve().parent.parent/'results'
    root.mkdir(parents=True, exist_ok=True)
    with (root/'v05_contact_sweep.csv').open('w',newline='') as fh:
        w=csv.DictWriter(fh,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    a=np.array([r['angle_deg'] for r in rows])
    fig,ax=plt.subplots(figsize=(9,5))
    ax.plot(a,[r['x_reference_mm'] for r in rows],'-o',ms=3,label='Candidate kinematic x')
    ax.plot(a,[r['com_displacement_mm'] for r in rows],'--',label='COM displacement')
    for r in rows:
        if r['contact_switched']: ax.axvline(r['angle_deg'],color='tab:red',lw=.8,alpha=.45)
        if not r['solver_success']: ax.axvline(r['angle_deg'],color='black',lw=1.3,alpha=.7)
    ax.set(xlabel='Magnet angle (deg)',ylabel='Displacement (mm)',
           title='v0.5 contact-node tracking: switches UNRESOLVED (red lines)')
    ax.grid(alpha=.25);ax.legend();fig.tight_layout()
    fig.savefig(root/'v05_contact_sweep.png',dpi=175);plt.close(fig)
    fig,ax=plt.subplots(figsize=(8,5))
    for j in np.unique(np.linspace(0,len(rows)-1,6).astype(int)):
        xy=1e3*shapes[j];ax.plot(xy[:,0],xy[:,1],'-o',ms=2,label=f"{rows[j]['angle_deg']:.0f} deg")
    ax.axhline(0,color='black');ax.set_aspect('equal',adjustable='datalim')
    ax.set(xlabel='x (mm)',ylabel='z (mm)',title='v0.5 shapes (not validated rolling)')
    ax.grid(alpha=.25);ax.legend(fontsize=8);fig.tight_layout()
    fig.savefig(root/'v05_contact_shapes.png',dpi=175);plt.close(fig)
    switches=sum(r['contact_switched'] for r in rows)
    failed=sum(not r['solver_success'] for r in rows)
    large=sum(r['large_increment'] for r in rows)
    note=(f'# v0.5 contact-kinematics diagnostics\n\n'
          f'Computational sequence: {s.steps} angles; {p.segments} links.\n\n'
          f'- Unresolved contact switches: {switches}\n'
          f'- Failed shape optimizations: {failed}\n'
          f'- Translation increments over {s.max_increment_mm} mm: {large}\n'
          f'- Final candidate reference x: {rows[-1]["x_reference_mm"]:.5f} mm\n\n'
          'A persistent material contact node is held fixed horizontally *between two computed shapes*.\n'
          'On contact-switch steps x is deliberately frozen and flagged UNRESOLVED; this is not a\n'
          'physical solution for rolling or slipping. The shape solver uses the prior horizontal\n'
          'coordinate, so the translated configuration is not a fully coupled equilibrium.\n'
          'No contact forces, friction feasibility, inertia, contact impulses, proper continuous\n'
          'contact transitions, self-contact constraints, or experimental accuracy are established.\n'
          'DO NOT report final x as predicted rolling displacement. This is a diagnostic prototype.\n')
    (root/'v05_LIMITATIONS.md').write_text(note)
    for name in ('v05_contact_sweep.csv','v05_contact_sweep.png','v05_contact_shapes.png','v05_LIMITATIONS.md'):
        print('SAVED:',root/name)
    print(f'SUMMARY: contact switches={switches}, optimizer failures={failed}, big increments={large}')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--segments',type=int,default=12)
    parser.add_argument('--steps',type=int,default=37)
    parser.add_argument('--contact-tol-um',type=float,default=1.0)
    args=parser.parse_args()
    # Explicit reference values avoid silently inheriting old placeholder defaults.
    p=replace(Parameters(segments=args.segments),young_pa=84_500.,magnetization_a_m=62_000.,magnet_z_m=-0.04102)
    s=Settings(steps=args.steps,contact_tol_um=args.contact_tol_um)
    print('ME696 v0.5 | candidate contact-node kinematics, NOT validated rolling')
    rows,shapes=run(p,s)
    save(rows,shapes,p,s)
    if any(not r['solver_success'] for r in rows):
        print('WARNING: optimizer failures; results preliminary',file=sys.stderr)
    if any(r['contact_switched'] for r in rows):
        print('WARNING: contact switches unresolved; not a physically continuous trajectory',file=sys.stderr)

if __name__=='__main__': main()
