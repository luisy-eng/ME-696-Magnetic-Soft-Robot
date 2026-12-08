#!/usr/bin/env python3
"""Analytical verification of spatial material-frame magnetic programming."""
import numpy as np
from magnetization_patterns_v15 import PatternedGroundedStrip, PATTERNS

def main():
    for name in PATTERNS:
        m=PatternedGroundedStrip(pattern=name)
        q=m.initially_straight(z0=.001)
        q[2:]=np.linspace(-.7,.95,m.p.n)
        field=m.commanded_angle(0.,'no_switch')
        U,Q,_=m.magnetic_energy_force(q,field)
        errors=[]
        for k in range(m.nd):
            h=1e-7 if k<2 else 1e-5
            qp=q.copy();qm=q.copy();qp[k]+=h;qm[k]-=h
            up=m.magnetic_energy_force(qp,field)[0];um=m.magnetic_energy_force(qm,field)[0]
            errors.append(abs(-(up-um)/(2*h)-Q[k]) / max(1e-9,abs(Q[k])))
        assert max(errors)<2e-4,(name,max(errors))
        assert len(m.material_angles)==m.p.n
        print('PASS',name,'max_relative_force_gradient_error',max(errors))
    beta=PatternedGroundedStrip(pattern='harmonic_45').material_angles
    assert abs((beta[-1]-beta[0])-2*np.pi*11/12)<1e-10
    print('PASS: material-frame harmonic pattern and energy-derived generalized forces')
if __name__=='__main__':main()
