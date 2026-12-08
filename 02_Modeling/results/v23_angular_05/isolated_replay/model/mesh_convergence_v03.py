"""ME 696 v0.3 equilibrium solver mesh-refinement diagnostic.
Run from 02_Modeling/model: python3 mesh_convergence_v03.py
Physical parameters are illustrative; this is a numerical test, not empirical validation.
"""
from dataclasses import replace
from pathlib import Path
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from magnetic_strip import Parameters
from free_translation_strip import optimize_translation, SearchSettings

MESHES = (10, 14, 18, 24, 32)
GRID = np.linspace(0.0, 1.0, 201)
OUTDIR = Path(__file__).resolve().parent.parent / 'results'
OUTDIR.mkdir(parents=True, exist_ok=True)

# Multiple starts are essential: the energy is nonconvex.
settings = SearchSettings(x_seeds_mm=(-2.0, 0.0, 2.0),
                          theta_seeds_rad=(-1.4, -0.7, 0.0, 0.7, 1.4),
                          maxiter=1200)
results=[]
profiles={}
for n in MESHES:
    p=replace(Parameters(), segments=n)
    sol=optimize_translation(p, 'dipole', settings)
    coords=sol['nodes_m']*1000
    s=np.linspace(0,1,len(coords))
    profiles[n]=np.stack((np.interp(GRID,s,coords[:,0]),
                          np.interp(GRID,s,coords[:,1])),axis=1)
    results.append(dict(segments=n, success=sol['success'],
                        boundary_hit=sol['boundary_hit'],
                        x_reference_mm=sol['x_mm'],
                        max_height_mm=float(coords[:,1].max()),
                        min_height_mm=float(coords[:,1].min()),
                        energy_j=float(sol['energy_j']),
                        min_node_gap_mm=1000*float(sol['min_gap_m'])))
    row=results[-1]
    print(f"N={n:2d} success={row['success']} bound={row['boundary_hit']} "
          f"x_ref={row['x_reference_mm']:+.5f} mm "
          f"zmax={row['max_height_mm']:.5f} mm "
          f"E={row['energy_j']:.7e} J")

# Compare full coordinate functions at the same normalized arclength.
# No rigid re-alignment: horizontal equilibrium location is part of the answer.
ref=profiles[MESHES[-1]]
for r in results:
    delta=profiles[r['segments']]-ref
    r['rms_shape_error_to_finest_mm']=float(np.sqrt(np.mean(np.sum(delta**2,axis=1))))
    print(f"  N={r['segments']:2d} full-shape RMS vs N={MESHES[-1]}: "
          f"{r['rms_shape_error_to_finest_mm']:.6f} mm")

with (OUTDIR/'v03_mesh_convergence.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(results[0]))
    w.writeheader(); w.writerows(results)

fig,ax=plt.subplots(figsize=(8,5))
for n in MESHES:
    xy=profiles[n]
    ax.plot(xy[:,0],xy[:,1],label=f'{n} segments')
ax.axhline(0,color='black',lw=1)
ax.set(xlabel='x (mm)',ylabel='z (mm)',title='v0.3 dipole: mesh-refinement shape comparison')
ax.grid(alpha=0.3);ax.set_aspect('equal',adjustable='datalim');ax.legend()
fig.tight_layout();fig.savefig(OUTDIR/'v03_mesh_convergence.png',dpi=180);plt.close(fig)

if any(not r['success'] for r in results):
    print('WARNING: at least one mesh optimization did not report success')
if any(r['boundary_hit'] for r in results):
    print('WARNING: an optimum lies at the chosen horizontal search boundary')
print('DONE: results/v03_mesh_convergence.csv and .png')
print('NOTE: inspect stable shapes and outcomes; passing optimization is not physical validation.')
