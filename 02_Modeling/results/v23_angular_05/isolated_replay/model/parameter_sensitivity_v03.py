from free_translation_strip import SearchSettings
"""ME 696 v0.3 one-at-a-time parameter sensitivity; assumes working v0.3 files.

Run in 02_Modeling/model: python3 parameter_sensitivity_v03.py
Outputs ../results/v03_parameter_sensitivity.csv and .png.
Equilibrium predictions are not validation or rolling trajectories.
"""
from dataclasses import replace
from pathlib import Path
import csv
import numpy as np
from magnetic_strip import Parameters
from free_translation_strip import optimize_translation


def main():
    out = Path(__file__).resolve().parent.parent / 'results'
    out.mkdir(parents=True, exist_ok=True)
    base = Parameters(segments=12)
    cases = [('baseline', 'baseline', 1.0, base)]
    for name, factors in [('young_pa',(0.5,2.0)),
                          ('magnetization_a_m',(0.5,2.0)),
                          ('magnet_br_t',(0.9,1.1))]:
        for factor in factors:
            cases.append((name, name, factor, replace(base, **{name:getattr(base,name)*factor})))
    for delta_mm in (-2.0,2.0):
        cases.append(('magnet_z_m','magnet_z_m',delta_mm,
                      replace(base,magnet_z_m=base.magnet_z_m + delta_mm*1e-3)))
    rows=[]
    for label, name, factor, p in cases:
        sol=optimize_translation(p, 'dipole', settings=SearchSettings(x_seeds_mm=(-2.0, 0.0, 2.0),
                          theta_seeds_rad=(-1.4, -0.7, 0.0, 0.7, 1.4),
                          maxiter=1200))
        nodes=np.asarray(sol['nodes_m'])
        row={'parameter':name,'variation':factor,'success':sol['success'],
             'boundary_hit':sol['boundary_hit'],'x_mm':sol['x_mm'],
             'max_z_mm':float(1e3*np.max(nodes[:,1])),
             'energy_j':sol['energy_j'],
             'min_clearance_m':sol['min_gap_m']}
        rows.append(row)
        print(f"{name:20s} {factor:+.3f}  x={row['x_mm']:+.4f} mm  zmax={row['max_z_mm']:.4f} mm  success={row['success']}  bound={row['boundary_hit']}")
    dest=out/'v03_parameter_sensitivity.csv'
    with dest.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader();writer.writerows(rows)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    tags=['Base','E /2','E x2','M /2','M x2','Br -10%','Br +10%','z -2mm','z +2mm']
    fig,ax=plt.subplots(figsize=(10,4))
    xx=np.arange(len(rows));ax.plot(xx,[r['max_z_mm'] for r in rows],'-o')
    ax.set_xticks(xx,tags,rotation=30,ha='right')
    ax.set_ylabel('Maximum strip centerline height (mm)')
    ax.set_title('v0.3 one-at-a-time parameter sensitivity — illustrative model')
    ax.grid(alpha=.3);fig.tight_layout()
    fig.savefig(out/'v03_parameter_sensitivity.png',dpi=170)
    print('SAVED:',dest, 'and v03_parameter_sensitivity.png')

if __name__=='__main__':main()
