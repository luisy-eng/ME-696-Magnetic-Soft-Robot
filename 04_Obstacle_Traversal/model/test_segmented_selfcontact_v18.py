#!/usr/bin/env python3
"""v1.8 independent capsule contact geometry/energy/force regression tests."""
import numpy as np
from _segmented_dynamics_v12_reference import Parameters
from segmented_selfcontact_v18 import FiniteThicknessStrip,closest_segments
from segmented_impact_v17 import equilibrium_from_v16_geometry
from pathlib import Path

p=Parameters(kn=2000.,cn=.005,bending_damping=2e-11)
m=FiniteThicknessStrip(p,pattern='harmonic_minus90')
a=np.array([0.,0.]);b=np.array([1.,0.]);c=np.array([.5,-1.]);d=np.array([.5,1.])
s,t,pa,pb=closest_segments(a,b,c,d)
assert np.linalg.norm(pa-pb)<1e-12 and abs(s-.5)<1e-12 and abs(t-.5)<1e-12
_,_,pa,pb=closest_segments(a,b,np.array([0.,.4]),np.array([1.,.4]))
assert abs(np.linalg.norm(pa-pb)-.4)<1e-12
q=m.initially_straight(.001)
sc=m.self_contacts(q)
assert sc['active_pairs']==0 and sc['max_overlap_m']==0 and np.allclose(sc['Q'],0)
# A deterministic, strongly curled but non-coincident segment configuration.
# Find a smooth perturbed configuration with nonzero contact and distinct closest points.
chosen=None
rng=np.random.default_rng(918)
for _ in range(500):
    qq=q.copy()
    qq[2:]=np.linspace(-2.,3.8,p.n)+rng.normal(0,.12,p.n)
    S=m.self_contacts(qq)
    if S['active_pairs'] and S['max_overlap_m']>2e-6 and S['max_overlap_m']<p.thickness*.9:
        chosen=qq;break
assert chosen is not None,'Could not generate contact test configuration'
S=m.self_contacts(chosen,with_force=False)
# Force is negative potential gradient, except at nonsmooth closest-pair transitions.
fd=np.zeros(m.nd)
for i in range(m.nd):
    h=2e-9 if i<2 else 1e-7
    qa=chosen.copy();qb=chosen.copy();qa[i]+=h;qb[i]-=h
    fd[i]=(m.self_contacts(qa,with_force=False)['potential_J']-
           m.self_contacts(qb,with_force=False)['potential_J'])/(2*h)
err=np.linalg.norm(fd+S['Q'])/max(np.linalg.norm(fd),1e-24)
assert err<2e-3, f'self contact force/energy gradient discrepancy {err:.3g}'
assert np.linalg.norm(S['Q'][:2])<1e-8,'Internal contact must not create global translation force'
# Test force superposition: set self stiffness=0 to disable self-contact mechanics.
zero=FiniteThicknessStrip(p,pattern='harmonic_minus90',self_kn=0.,self_cn=0.)
q0=chosen;v=np.zeros(m.nd);field=m.commanded_angle(0,'no_switch')
a0=zero.acceleration_ground(q0,v,field)[0]
a1=m.acceleration_ground(q0,v,field)[0]
assert np.linalg.norm(a1-a0)>0,'Nonzero self-contact force should modify acceleration'
# Existing v1.6 equilibrium is NOT invalidated just because no new forces initially act.
root=Path(__file__).resolve().parents[1]
geo=root/'results/v16_curled_takeoff/v16_equilibrium_nodes.csv'
if geo.exists():
    initial,_=equilibrium_from_v16_geometry(m,geo)
    assert np.isfinite(m.self_contacts(initial)['min_clearance_m'])
print('PASS: capsule closest points; no-contact zero; self-contact energy gradient; Newton internal-force balance; contact modifies dynamics')
print('self_gradient_relative_error:',err)
print('self_contact_test_overlap_mm:',S['max_overlap_m']*1e3)
