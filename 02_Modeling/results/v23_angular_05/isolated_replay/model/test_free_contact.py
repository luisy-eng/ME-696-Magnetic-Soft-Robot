"""Sanity checks for grounded free-orientation deformation model (not validation)."""
import numpy as np
from dataclasses import replace
from magnetic_strip import Parameters
from free_contact_strip import grounded_geometry,free_energy,solve_free

p=Parameters(segments=10)
a=np.linspace(-0.7,0.9,p.segments)
xyz=grounded_geometry(a,p)
assert np.min(xyz[:,1])>=p.thickness_m/2-1e-12
assert np.isclose(np.min(xyz[:,1]),p.thickness_m/2,atol=1e-12)
assert np.allclose(np.linalg.norm(np.diff(xyz,axis=0),axis=1),p.length_m/p.segments,rtol=1e-10)
print('PASS: no floor penetration, at least one grounded node; link lengths preserved')

# Without magnetization and with prescribed horizontal reference, a straight
# horizontal strip is a minimum; global heading is not clamped.
p0=replace(p,magnetization_a_m=0)
flat=solve_free(p0,'uniform',starts=(0.0,))
assert abs(flat['energy_j'])<1e-16
print('PASS: zero magnetic drive gives flat, zero-bending-energy equilibrium')

z=np.zeros(p.segments)
sol=solve_free(p,'uniform')
assert np.isfinite(sol['energy_j']) and sol['min_gap_m']>=-1e-12
assert sol['energy_j']<=free_energy(z,p,'uniform')+1e-12
print('PASS: finite equilibrium energy, nonpenetration, energy lower than straight horizontal state')

# Uniform field energy is unchanged by translating the strip in X.
e1=free_energy(a,p,'uniform',x_offset_m=0)
e2=free_energy(a,p,'uniform',x_offset_m=0.002)
assert np.isclose(e1,e2,atol=1e-15)
print('PASS: uniform field is invariant to horizontal position')

# Dipole energy depends on X position.
e3=free_energy(a,p,'dipole',x_offset_m=0)
e4=free_energy(a,p,'dipole',x_offset_m=0.002)
assert np.isfinite(e3) and np.isfinite(e4) and not np.isclose(e3,e4,atol=1e-13)
print('PASS: nonuniform field responds to X displacement')

for n in (10,14,18):
    pn=replace(p,segments=n)
    sn=solve_free(pn,'uniform',starts=(0.0,))
    print('MESH:',n,'success=',sn['success'],'tip_z_mm=',round(sn['tip_z_mm'],5))
print('NOTE: these are numerical sanity tests, NOT experimentally validated behavior.')
