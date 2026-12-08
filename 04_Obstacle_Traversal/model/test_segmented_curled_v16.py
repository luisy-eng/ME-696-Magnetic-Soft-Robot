#!/usr/bin/env python3
"""Fast v1.6 geometry/self-contact and patterned force-law regression checks."""
import numpy as np
from segmented_curled_takeoff_v16 import self_contact_audit,simulate_case
from magnetization_patterns_v15 import PatternedGroundedStrip, initial_seeds
from _segmented_dynamics_v12_reference import Parameters

def test():
    t=.000185
    a=np.array([[0.,0.],[.001,0.],[.002,0.],[.003,0.]])
    s=self_contact_audit(a,t)
    assert s['centerline_intersection_count']==0 and s['finite_thickness_proxy_pass']
    b=np.array([[0,0],[.001,.001],[0,.001],[.001,0]],float)
    s=self_contact_audit(b,t)
    assert s['centerline_intersection_count']>0 and not s['finite_thickness_proxy_pass']
    model=PatternedGroundedStrip(Parameters(kn=2000,cn=.005,bending_damping=2e-11),pattern='harmonic_45')
    seed=initial_seeds(model)['horizontal']
    q,eq=model.equilibrate(seed,maxiter=1600)
    assert eq['equilibrium_gradient_norm_scaled'] < 1e-5
    assert eq['required_stiction_within_bound']
    s,trace,_=simulate_case(model,q,'no_switch',2e-6,.00004)
    assert abs(s['com_delta_z_mm']) < 0.01 and not s['flight_detected']
    print('PASS: self-contact screen control geometries, pattern equilibrium residual, and no-switch stability')

if __name__=='__main__':test()
