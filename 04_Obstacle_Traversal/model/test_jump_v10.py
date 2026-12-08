#!/usr/bin/env python3
"""Fast independent unit tests of the v1.0 geometry and force laws."""
import math
import numpy as np
from jump_force_contact_v10 import (L,W,H,E,RHO,M,MASS,EI,STEP_H,STEP_W,
    STEP_X,RADIUS,SAMPLE_U,shape_and_jac,arc_shape,field,obstacle_penetration,
    derivative,MAG_Z)

def main():
    assert abs(MASS-RHO*L*W*H)<1e-15
    assert abs(EI-E*W*H**3/12)<1e-18
    assert abs(STEP_H/H-10)<1e-10
    for alpha in [0.001,1.5,3.,4.5]:
        r, jp, ja=shape_and_jac(.25,alpha,SAMPLE_U)
        assert np.linalg.norm(r.mean(axis=0))<1e-12
        # Arc length for discretized nodes approaches the actual 3.7mm centerline.
        total=np.linalg.norm(np.diff(r,axis=0),axis=1).sum()
        assert abs(total-L)/L<.002, (alpha,total)
        dh=1e-6
        rp=shape_and_jac(.25+dh,alpha,SAMPLE_U)[0]
        rm=shape_and_jac(.25-dh,alpha,SAMPLE_U)[0]
        assert np.max(np.abs((rp-rm)/(2*dh)-jp))<1e-7
        rap=shape_and_jac(.25,alpha+dh,SAMPLE_U)[0]
        ram=shape_and_jac(.25,alpha-dh,SAMPLE_U)[0]
        assert np.max(np.abs((rap-ram)/(2*dh)-ja))<1e-7
    # Dipole field finite and stronger closer to magnet
    assert np.linalg.norm(field(np.array([[0.,-.02]]),0))>np.linalg.norm(field(np.array([[0.,0.]]),0))
    # Step collision at inside vs far-away point
    dep,n=obstacle_penetration(np.array([STEP_X+STEP_W/2,STEP_H/2]))
    assert dep>RADIUS and np.linalg.norm(n)>0.99
    dep,_=obstacle_penetration(np.array([-.01,STEP_H/2]))
    assert dep==0
    # Ground-exempt gravity and no magnetic torque with M=0 can be verified
    # separately by evaluating the explicit generalized force expression.
    print('PASS: dimensions, 10t step, inextensible geometry, geometric derivatives, dipole field, obstacle normal')
if __name__=='__main__':main()
