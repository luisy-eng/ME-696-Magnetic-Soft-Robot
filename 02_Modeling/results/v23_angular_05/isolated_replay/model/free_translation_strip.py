"""ME696 v0.3: quasi-static free horizontal position + grounded angular strip.

Extends the *uploaded* v0.2 model (free_contact_strip.py). Important limitations:
- Equilibria, not time trajectories or rolling dynamics.
- Strip is constrained to always have at least one grounded centerline node.
- Contact enforced via minimum node height; ignores segment interior clearance,
  friction, normal reaction force distribution, gravity, and hysteresis.
- x bounds represent a chosen numerical search window, NOT the XY stage travel.
- Dipole is an approximation and material values are illustrative, uncalibrated.
"""
from dataclasses import dataclass
from pathlib import Path
import numpy as np
from scipy.optimize import minimize

from magnetic_strip import Parameters
from free_contact_strip import free_energy, grounded_geometry, solve_free


@dataclass(frozen=True)
class SearchSettings:
    x_min_mm: float = -3.0
    x_max_mm: float = 3.0
    x_seeds_mm: tuple = (-2.0, 0.0, 2.0)
    theta_seeds_rad: tuple = (-0.35, 0.0, 0.35)
    maxiter: int = 500
    energy_scale: float = 1e8


def optimize_translation(p=None, mode='dipole', settings=None):
    """Jointly optimize absolute link angles and horizontal shift (millimeters).

    In uniform field, horizontal translation is an exact neutral mode, so no
    unique x can be predicted. Uniform-field calls intentionally return the
    fixed-x reference equilibrium with a degeneracy flag.
    """
    if p is None: p = Parameters(segments=12)
    if settings is None: settings = SearchSettings()
    if settings.x_max_mm <= settings.x_min_mm: raise ValueError('invalid x window')
    if mode not in ('dipole','uniform'): raise ValueError('mode must be dipole or uniform')

    if mode == 'uniform':
        fixed = solve_free(p, mode, x_offset_m=0.0)
        return dict(fixed, x_mm=0.0, translation_identifiable=False,
                    boundary_hit=False, bounds_mm=(settings.x_min_mm, settings.x_max_mm),
                    warning='Uniform field yields no x-dependent magnetic energy; x=0 is a reference, NOT a position prediction.')

    best = None
    bounds = [(None, None)] * p.segments + [(settings.x_min_mm, settings.x_max_mm)]
    for theta0 in settings.theta_seeds_rad:
        for x0 in settings.x_seeds_mm:
            x0 = float(np.clip(x0, settings.x_min_mm, settings.x_max_mm))
            guess = np.r_[np.full(p.segments, theta0), x0]
            def obj(q):
                return settings.energy_scale * free_energy(q[:-1], p, mode, q[-1]*1e-3)
            res = minimize(obj, guess, method='L-BFGS-B', bounds=bounds,
                           options={'maxiter':settings.maxiter,'ftol':1e-11,'gtol':5e-6})
            if (best is None or (res.success and not best.success) or
                (res.success == best.success and res.fun < best.fun)):
                best = res

    q = best.x
    x_mm = float(q[-1])
    nodes = grounded_geometry(q[:-1], p, x_mm * 1e-3)
    tol = 0.015
    boundary_hit = bool(min(abs(x_mm - settings.x_min_mm),abs(x_mm - settings.x_max_mm)) < tol)
    return {
        'nodes_m':nodes, 'theta_rad':q[:-1], 'x_mm':x_mm,
        'energy_j':free_energy(q[:-1], p, mode, x_mm*1e-3),
        'success':bool(best.success),'message':str(best.message),
        'tip_z_mm':float(1000*nodes[-1,1]),
        'min_gap_m':float(np.min(nodes[:,1]-p.thickness_m/2)),
        'translation_identifiable':not boundary_hit,
        'boundary_hit':boundary_hit,
        'bounds_mm':(settings.x_min_mm, settings.x_max_mm),
        'warning':('Best result is at the imposed x bound: do not interpret as a predicted resting position.'
                   if boundary_hit else 'Quasi-static predicted x within bounded window; not a dynamic rolling trajectory.'),
    }


def demo():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    p = Parameters(segments=12)
    sol = optimize_translation(p, 'dipole', settings=SearchSettings(x_seeds_mm=(-2.0, 0.0, 2.0),
                          theta_seeds_rad=(-1.4, -0.7, 0.0, 0.7, 1.4),
                          maxiter=1200))
    # Fair comparison: same angle seeds and numerical settings,
    # but horizontal translation constrained to x = 0.
    settings = SearchSettings(
        x_seeds_mm=(-2.0, 0.0, 2.0),
        theta_seeds_rad=(-1.4, -0.7, 0.0, 0.7, 1.4),
        maxiter=1200
    )

    candidates = []
    for angle in settings.theta_seeds_rad:
        initial = np.full(p.segments, angle)

        result = minimize(
            lambda q: settings.energy_scale *
                      free_energy(q, p, 'dipole', 0.0),
            initial,
            method='L-BFGS-B',
            options={
                'maxiter': settings.maxiter,
                'ftol': 1e-11,
                'gtol': 5e-6
            }
        )
        candidates.append(result)

    successful = [r for r in candidates if r.success]
    if not successful:
        raise RuntimeError("Fixed-position multistart search failed.")

    best = min(successful, key=lambda r: r.fun)

    fixed = {
        'nodes_m': grounded_geometry(best.x, p, 0.0),
        'energy_j': free_energy(best.x, p, 'dipole', 0.0),
        'success': bool(best.success)
    }

    outdir=Path(__file__).resolve().parent.parent/'results'
    outdir.mkdir(exist_ok=True,parents=True)
    fig,ax=plt.subplots(figsize=(8,4.5))
    for item,name in ((fixed,'Prescribed x=0 (v0.2)'),(sol,'Jointly optimized x (v0.3)')):
        xy=1000*item['nodes_m']
        ax.plot(xy[:,0],xy[:,1],'-o',lw=1.7,ms=3,label=name)
    ax.axhline(0,c='black',lw=1,label='Dish z=0')
    ax.set_xlabel('x (mm)');ax.set_ylabel('z (mm)')
    ax.set_title('Free translation comparison — illustrative, not validated')
    ax.grid(alpha=.3);ax.set_aspect('equal',adjustable='datalim');ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(outdir/'v03_translation_comparison.png',dpi=180);plt.close(fig)
    print('fixed x=0 energy_j=',f'{fixed["energy_j"]:.7e}','success=',fixed['success'])
    print('free x_mm=',round(sol['x_mm'],5),'energy_j=',f'{sol["energy_j"]:.7e}',
          'success=',sol['success'],'boundary_hit=',sol['boundary_hit'])
    print('WARNING:',sol['warning'])

if __name__ == '__main__': demo()
