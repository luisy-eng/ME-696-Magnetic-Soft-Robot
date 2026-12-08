#!/usr/bin/env python3
"""Regression checks for v1.4. Run: python3 test_segmented_ground_v14.py"""
import math
import numpy as np
from scipy.optimize._numdiff import approx_derivative
from _segmented_dynamics_v12_reference import Parameters
from segmented_magnetic_v13 import MagneticParameters
from segmented_ground_takeoff_v14 import GroundedJump,simulate


def main():
    p=Parameters(kn=2000.,cn=.005,bending_damping=2e-11)
    m=GroundedJump(p,MagneticParameters())
    q=m.initially_straight(z0=0.001)
    q[2:]=np.linspace(-.65,.65,p.n)
    field=m.commanded_angle(0.,'no_switch')
    qs,e=m.equilibrate(q)
    assert e['polish_success'],e
    assert e['equilibrium_gradient_norm_scaled']<1e-5,e
    assert e['required_stiction_within_bound'],e
    assert e['max_penetration_mm']<0.005,e
    _,g=m.energy_gradient(qs,field)
    assert np.max(np.abs(g[1:]))<1e-10,e
    # independently check contact force is conservative at zero velocity
    Ec,gc,depth=m.ground_potential_gradient(qs)
    Q,N,pen=m.ground_force(qs,np.zeros(m.nd))
    assert np.allclose(Q,-gc,atol=1e-12),np.max(abs(Q+gc))
    assert N>=0 and pen>=0 and abs(depth-pen)<1e-14
    # no switch should not drift from the equilibrated state
    no,_,_=simulate(m,qs,'no_switch',2e-6,0.0001)
    assert abs(no['com_delta_z_mm'])<1e-6,no
    assert abs(no['com_delta_x_mm'])<1e-6,no
    # vertical gravity and contact can only create upward ground reaction
    raised=qs.copy();raised[1]+=0.01
    Fc,Nraised,_=m.ground_force(raised,np.zeros(m.nd))
    assert Nraised==0. and np.max(abs(Fc))==0.
    # zero magnetization truly removes magnetic generalized loads
    m0=GroundedJump(p,MagneticParameters(magnetization_A_per_m=0))
    _,F,_=m0.magnetic_energy_force(qs,field)
    assert np.all(F==0)
    print('PASS: 12-link magnetic/contact energy gradient, balanced static state, stiction bound, small static penetration, no-switch stability, unilateral floor reaction, zero-magnetization limit')
    print('static_gradient_norm_scaled:',e['equilibrium_gradient_norm_scaled'])
    print('static_penetration_mm:',e['max_penetration_mm'])
    print('static_initial_bending_strain_proxy:',e['max_bending_outer_fiber_strain_proxy'])
    print('no_switch_com_delta_z_mm:',no['com_delta_z_mm'])
    print('NO JUMP/TRAVERSAL CERTIFIED')

if __name__=='__main__':main()
