#!/usr/bin/env python3
"""Focused v1.9 verifications (run from any directory)."""
import numpy as np
from segmented_contact_equilibrium_v19 import ContactEquilibratedStrip,static_audit
from segmented_impact_v17 import equilibrium_from_v16_geometry
from pathlib import Path

def main():
    m=ContactEquilibratedStrip(pattern='harmonic_minus90',hardening=1.)
    q=m.initially_straight(z0=m.p.radius)
    q[2:]=np.linspace(-.3,.7,m.p.n)**2*2.3
    q[1]+=0.0002 # avoid finite-difference crossing non-smooth floor activation
    grad=m.bending_gradient(q)
    for j in range(2,m.nd):
        h=1e-6; qp=q.copy();qm=q.copy();qp[j]+=h;qm[j]-=h
        fd=(m.bending_energy(qp)-m.bending_energy(qm))/(2*h)
        assert abs(fd-grad[j])<1e-13,(j,fd,grad[j])
    em,gm=m.energy_gradient(q,m.commanded_angle(0,'no_switch'))
    for j in (1,3,6,10,13):
        h=1e-6 if j>=2 else 1e-9
        qp=q.copy();qm=q.copy();qp[j]+=h;qm[j]-=h
        fd=(m.energy_gradient(qp,m.commanded_angle(0,'no_switch'))[0]-m.energy_gradient(qm,m.commanded_angle(0,'no_switch'))[0])/(2*h)
        assert abs(fd-gm[j])<max(1e-11,1e-5*abs(fd)),(j,fd,gm[j])
    # Verify contact-consistent optimized equilibrium against a sample reference
    reference=Path(__file__).resolve().parents[1]/'results/v16_curled_takeoff/v16_equilibrium_nodes.csv'
    if not reference.exists():
        print('PASS: nonlinear bending and total-energy derivatives (reference equilibrium CSV not installed)')
        return
    m0=ContactEquilibratedStrip(pattern='harmonic_minus90',hardening=0.)
    q0,_=equilibrium_from_v16_geometry(m0,reference)
    q1,diag=m0.equilibrate(q0,maxiter=400)
    audit=static_audit(m0,q1,diag)
    assert audit['gradient_norm_scaled']<1e-4,audit
    assert audit['max_self_overlap_mm']<1e-3,audit
    assert audit['max_ground_penetration_mm']<.005,audit
    print('PASS: nonlinear hinge energy gradient, total energy gradient, contact-consistent equilibrium')
    print('initial_strain_proxy',audit['bending_strain_proxy'],'initial_self_overlap_mm',audit['max_self_overlap_mm'])

if __name__=='__main__':main()
