"""ME696 v0.4: friction-limited quasi-static magnet-rotation sweep.

Research prototype, NOT a fully validated rolling simulator.
A rate-independent incremental energy minimization adds Coulomb-like
translation dissipation to the existing 2D magnetoelastic/ground-contact
model. It does not enforce local tangential no-slip constraints, finite-
thickness self-contact, rolling kinematics, or inertial dynamics. Horizontal
motion is energy-gradient-driven drift/slip, NOT necessarily pure rolling.

Run from 02_Modeling/: python3 model/rolling_contact_v04.py
Optional: --segments 12 --steps 25 --mu 0.35 --density 1800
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
from free_contact_strip import free_energy, grounded_geometry


@dataclass(frozen=True)
class RollingSettings:
    steps: int = 13               # including identical beginning/end magnetic angle
    mu: float = 0.35              # ASSUMED effective dry-friction coefficient
    density_kg_m3: float = 1800.0 # ASSUMED effective strip mass density
    gravity_m_s2: float = 9.80665
    max_x_mm: float = 6.0          # numerical search window, NOT apparatus travel
    regularizer_um: float = 0.01  # smoothing of |dx|; 0.01 micrometers
    maxiter: int = 550
    energy_scale: float = 1e8


def friction_force_n(p: Parameters, s: RollingSettings) -> float:
    mass = s.density_kg_m3 * p.length_m * p.width_m * p.thickness_m
    return s.mu * mass * s.gravity_m_s2


def horizontal_com_mm(nodes: np.ndarray) -> float:
    return float(1000 * np.mean((nodes[:-1, 0] + nodes[1:, 0]) / 2))


def solve_step(p: Parameters, s: RollingSettings, angle: float,
               prev_theta: np.ndarray, prev_x_mm: float):
    """Minimize U(theta,x,angle) + F_f * sqrt((x-xprev)^2 + eps^2).

    The absolute constant in the smooth friction potential is irrelevant.
    Only horizontal REFERENCE-coordinate slip is resisted, not full rolling
    contact-point motion; treat all resulting trajectories as provisional.
    """
    pa = replace(p, magnet_angle_rad=float(angle))
    eps_m = s.regularizer_um * 1e-6
    force = friction_force_n(p, s)
    bounds = [(None, None)] * p.segments + [(-s.max_x_mm, s.max_x_mm)]
    best = None
    # Continuation plus small perturbations; no assertion of global optimality.
    seeds = [prev_theta, prev_theta + 0.12, prev_theta - 0.12]

    def objective(q):
        dx_m = (q[-1] - prev_x_mm) * 1e-3
        elastic_magnetic_j = free_energy(q[:-1], pa, 'dipole', q[-1] * 1e-3)
        translation_dissipation_j = force * (np.hypot(dx_m, eps_m) - eps_m)
        return s.energy_scale * (elastic_magnetic_j + translation_dissipation_j)

    for seed in seeds:
        initial = np.r_[seed, np.clip(prev_x_mm, -s.max_x_mm, s.max_x_mm)]
        res = minimize(objective, initial, method='L-BFGS-B', bounds=bounds,
                       options={'maxiter': s.maxiter, 'ftol': 1e-11, 'gtol': 5e-6})
        if (best is None or (res.success and not best.success) or
                (res.success == best.success and res.fun < best.fun)):
            best = res

    theta = np.asarray(best.x[:-1])
    x_mm = float(best.x[-1])
    nodes = grounded_geometry(theta, pa, x_mm * 1e-3)
    min_gap_m = float(np.min(nodes[:, 1] - pa.thickness_m / 2))
    if min_gap_m < -1e-9:
        raise RuntimeError(f'Floor penetration detected: {min_gap_m:g} m')
    x_boundary = abs(abs(x_mm) - s.max_x_mm) < 0.015
    return {
        'theta': theta, 'nodes': nodes, 'x_mm': x_mm,
        'com_x_mm': horizontal_com_mm(nodes),
        'z_max_mm': float(1000 * np.max(nodes[:, 1]) + 1000 * p.thickness_m / 2),
        'potential_j': free_energy(theta, pa, 'dipole', x_mm * 1e-3),
        'successful': bool(best.success), 'boundary_hit': x_boundary,
        'message': str(best.message), 'min_gap_m': min_gap_m,
    }


def run(p: Parameters, settings: RollingSettings):
    if settings.steps < 3 or p.segments < 3 or settings.mu < 0 or settings.density_kg_m3 <= 0:
        raise ValueError('Need >=3 steps/segments and nonnegative mu, positive density')
    if settings.max_x_mm <= 0 or settings.regularizer_um <= 0:
        raise ValueError('Need positive horizontal search window and regularization')
    angles = np.linspace(np.pi / 2, np.pi / 2 + 2 * np.pi, settings.steps)
    # Starting flat shape is a specified initial condition, not an equilibrated prep step.
    theta_prev = np.zeros(p.segments)
    x_prev = 0.0
    rows, shapes = [], []
    com0 = None
    for idx, angle in enumerate(angles):
        sol = solve_step(p, settings, angle, theta_prev, x_prev)
        if com0 is None:
            com0 = sol['com_x_mm']
        row = {
            'step': idx, 'magnet_angle_deg': float(np.degrees(angle) % 360),
            'unwrapped_angle_deg': float(np.degrees(angle)),
            'x_reference_mm': sol['x_mm'],
            'delta_x_reference_mm': sol['x_mm'] - x_prev,
            'com_x_mm': sol['com_x_mm'],
            'com_displacement_from_initial_mm': sol['com_x_mm'] - com0,
            'z_max_material_mm': sol['z_max_mm'],
            'potential_j': sol['potential_j'],
            'solver_success': sol['successful'],
            'boundary_hit': sol['boundary_hit'],
            'min_node_gap_mm': sol['min_gap_m'] * 1000,
        }
        rows.append(row)
        shapes.append(sol['nodes'])
        theta_prev, x_prev = sol['theta'], sol['x_mm']
        print(f"{idx:02d}/{settings.steps-1:02d}  angle={row['unwrapped_angle_deg']:6.1f} deg"
              f"  xref={row['x_reference_mm']:+.4f} mm"
              f"  COM-dx={row['com_displacement_from_initial_mm']:+.4f} mm"
              f"  ok={row['solver_success']}  bound={row['boundary_hit']}", flush=True)
    return rows, shapes


def save_results(rows, shapes, p, s, outdir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    outdir.mkdir(parents=True, exist_ok=True)
    csv_path = outdir / 'v04_rotation_sweep.csv'
    with csv_path.open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader(); w.writerows(rows)
    angles = [r['unwrapped_angle_deg'] for r in rows]
    fig, ax = plt.subplots(figsize=(8, 4.7))
    ax.plot(angles, [r['x_reference_mm'] for r in rows], 'o-', label='Reference coordinate x')
    ax.plot(angles, [r['com_displacement_from_initial_mm'] for r in rows], 's--',
            label='COM displacement from first solved frame')
    ax.set(xlabel='Magnet angle (degrees, unwrapped)', ylabel='Horizontal displacement (mm)',
           title='v0.4 preliminary friction-limited quasi-static sweep')
    ax.grid(alpha=.25); ax.legend(); fig.tight_layout()
    fig.savefig(outdir / 'v04_rotation_sweep.png', dpi=175); plt.close(fig)
    fig, ax = plt.subplots(figsize=(8, 5))
    pick = sorted(set(np.linspace(0, len(shapes)-1, 6).astype(int).tolist()))
    for k in pick:
        xy = 1e3 * shapes[k]
        ax.plot(xy[:, 0], xy[:, 1], '-o', lw=1.5, ms=2,
                label=f"{rows[k]['unwrapped_angle_deg']:.0f} deg")
    ax.axhline(0, color='black', lw=1)
    ax.set_aspect('equal', adjustable='datalim')
    ax.set(xlabel='Horizontal position x (mm)', ylabel='Centerline height z (mm)',
           title='v0.4 predicted equilibria (not verified rolling)')
    ax.grid(alpha=.25); ax.legend(fontsize=8); fig.tight_layout()
    fig.savefig(outdir / 'v04_rotation_shapes.png', dpi=175); plt.close(fig)
    note = f'''# ME696 v0.4: preliminary rotation-sweep model

The model rotates the permanent magnet's dipole moment from 90 to 450 degrees
and computes sequential equilibria of a grounded planar strip. The incremental
objective is U_bend + U_magnetic + mu*(rho*L*w*t*g)*|dx_reference| (smoothed).

Parameters: N={p.segments}, steps={s.steps}, mu={s.mu}, density={s.density_kg_m3} kg/m^3.
These friction and density parameters are assumptions, not measurements.

**THIS IS NOT A VERIFIED ROLLING MODEL.** The horizontal reference coordinate
can drift or stick but is not a no-slip rolling contact coordinate. The model
lacks local tangential contact, Coulomb friction complementarity, gravity
potential, inertia, collision/self-contact, and calibrated stage trajectories.
Even a nonzero end displacement does not establish rolling. A zero result does
not rule out observed rolling. Compare with video only as qualitative behavior
until contact-point kinematics are implemented and tested.

Reported COM displacement includes shape changes and is not necessarily the
physical translation of an undeforming body. Initial flat condition is imposed;
first output corresponds to first computed equilibrium at 90 degrees.

Results: v04_rotation_sweep.csv, v04_rotation_sweep.png,
v04_rotation_shapes.png.
'''
    (outdir / 'v04_LIMITATIONS.md').write_text(note)
    print('SAVED:', csv_path)
    print('SAVED:', outdir / 'v04_rotation_sweep.png')
    print('SAVED:', outdir / 'v04_rotation_shapes.png')
    print('SAVED:', outdir / 'v04_LIMITATIONS.md')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--segments', type=int, default=12)
    parser.add_argument('--steps', type=int, default=13)
    parser.add_argument('--mu', type=float, default=0.35)
    parser.add_argument('--density', type=float, default=1800)
    parser.add_argument('--max-x-mm', type=float, default=6.0)
    args = parser.parse_args()
    p = Parameters(segments=args.segments)
    s = RollingSettings(steps=args.steps, mu=args.mu,
                        density_kg_m3=args.density, max_x_mm=args.max_x_mm)
    root = Path(__file__).resolve().parent.parent
    outdir = root / 'results'
    print('ME696 v0.4 | QUASI-STATIC FRICTION-LIMITED PROTOTYPE, NOT PURE ROLLING')
    print(f'Assumptions: mu={s.mu}, density={s.density_kg_m3} kg/m^3'
          f', friction threshold={friction_force_n(p,s):.4g} N')
    rows, shapes = run(p, s)
    save_results(rows, shapes, p, s, outdir)
    print(f"SUMMARY: final xref={rows[-1]['x_reference_mm']:+.5f} mm,"
          f" COM displacement={rows[-1]['com_displacement_from_initial_mm']:+.5f} mm")
    if any(not r['solver_success'] for r in rows):
        print('WARNING: some optimizations did not converge', file=sys.stderr)
    if any(r['boundary_hit'] for r in rows):
        print('WARNING: horizontal search boundary hit; trajectory may be truncated', file=sys.stderr)

if __name__ == '__main__':
    main()
