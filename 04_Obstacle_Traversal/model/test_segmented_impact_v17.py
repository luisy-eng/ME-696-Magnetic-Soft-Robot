#!/usr/bin/env python3
"""Fast independent checks, plus optional saved-results regression verification."""
import argparse,json,sys
from pathlib import Path
import numpy as np
from segmented_impact_v17 import contact_state,json_safe,state_metrics,equilibrium_from_v16_geometry
from magnetization_patterns_v15 import PatternedGroundedStrip
from _segmented_dynamics_v12_reference import Parameters
from segmented_magnetic_v13 import MagneticParameters

def run():
    assert json_safe(np.bool_(True)) is True
    assert json_safe(np.float64(.25)) == .25
    assert json_safe(np.int64(4)) == 4
    m=PatternedGroundedStrip(Parameters(kn=2000.,cn=.005,bending_damping=2e-11),MagneticParameters(),'harmonic_minus90')
    q=m.initially_straight(z0=m.p.radius+1e-3)
    v=np.zeros(m.nd)
    pts,vel,depth,N,Ft=contact_state(m,q,v)
    assert len(N)==25 and np.all(N==0) and np.all(depth==0)
    z=state_metrics(m,q,v)
    assert z['airborne'] and z['max_ground_penetration_mm']==0.
    q[1]=m.p.radius-2e-6
    pts,vel,depth,N,Ft=contact_state(m,q,v)
    assert np.all(N>=0) and np.all(N[depth==0]==0)
    assert np.all(np.abs(Ft)<=m.p.mu*N+1e-15)
    z=state_metrics(m,q,v)
    assert not z['airborne']
    print('PASS: numpy JSON serialization; 25 contact samples; unilateral normal; friction bound; flight geometry')

    path=Path('04_Obstacle_Traversal/results/v17_full_switch/v17_summary.json')
    if path.exists():
        d=json.loads(path.read_text())
        x=d['patterns']['harmonic_minus90']['cases']
        assert not x['no_switch']['lift_off_detected']
        assert x['rapid_switch']['peak_penetration_mm']<.001
        assert x['rapid_switch']['normal_impulse_N_s']>=0
        assert x['rapid_switch']['maximum_strain_proxy']>.30
        print('PASS: stored −90° control and dynamic audit; note model exceeds small-strain limits')
    else:print('Stored-regression checks skipped (run v1.7 to generate outputs)')
if __name__=='__main__':run()
