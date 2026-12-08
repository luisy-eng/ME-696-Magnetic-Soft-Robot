"""Basic numerical assertions for ME696 v0.3 (NOT experimental validation)."""
from dataclasses import replace
import numpy as np
from magnetic_strip import Parameters
from free_contact_strip import free_energy, grounded_geometry, solve_free
from free_translation_strip import optimize_translation, SearchSettings

p=Parameters(segments=10)
s=SearchSettings(x_min_mm=-2.5, x_max_mm=2.5,
                 x_seeds_mm=(-1.0,0.0,1.0),theta_seeds_rad=(0.0,),maxiter=350)

uniform=optimize_translation(p,'uniform',s)
assert uniform['success'] and not uniform['translation_identifiable']
assert np.isclose(free_energy(uniform['theta_rad'],p,'uniform',-0.001),
                  free_energy(uniform['theta_rad'],p,'uniform',+0.001),rtol=0,atol=1e-18)
print('PASS: uniform field cannot determine horizontal x')

dipole=optimize_translation(p,'dipole',s)
assert dipole['success'],dipole['message']
assert s.x_min_mm-1e-8 <= dipole['x_mm'] <= s.x_max_mm+1e-8
assert dipole['min_gap_m'] >= -1e-12
lengths=np.linalg.norm(np.diff(dipole['nodes_m'],axis=0),axis=1)
assert np.max(np.abs(lengths-p.length_m/p.segments))<1e-11
print('PASS: optimized x bounded; no node-floor penetration; link lengths preserved')

fixed=solve_free(p,'dipole',x_offset_m=0.0)
# Joint space contains any fixed-x state, up to local-optimizer error.
print('DIAGNOSTIC: fixed E=',f'{fixed["energy_j"]:.6e}', 'free E=',f'{dipole["energy_j"]:.6e}')
print('DIAGNOSTIC: x=',round(dipole['x_mm'],5),'mm, boundary=',dipole['boundary_hit'])
print('NOTE: numerical sanity checks are NOT validation; boundary positions depend on chosen window.')
