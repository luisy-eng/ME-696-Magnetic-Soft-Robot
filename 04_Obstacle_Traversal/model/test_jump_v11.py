#!/usr/bin/env python3
"""Regression tests for v1.1 without changing prior code/results."""
import math, tempfile
from pathlib import Path
import numpy as np
import _v10_reference_v11 as m
import jump_equilibrated_takeoff_v11 as j

def par(kn=30.,cn=.015):
    return dict(kn=kn,cn=cn,mu=.35,vslip=.002,mag_phase=math.radians(45),
                mag_winding=math.radians(-360),alpha0=math.radians(250),
                rest_alpha=0.,phi0=0.,dphi=2e-9,dalpha=2e-9,
                approach_gap=.0002)

def main():
    q,eq=j.equilibrium(par(),-math.pi/2,-.0016,.0002)
    assert eq['initial_step_clearance_mm']>.19,eq
    assert abs(eq['static_vertical_acc_m_s2'])<.01,eq
    assert abs(eq['static_angular_acc_phi_rad_s2'])<.1,eq
    assert abs(eq['static_angular_acc_alpha_rad_s2'])<.1,eq
    assert eq['horizontal_magnetic_force_within_friction_bound'],eq
    r=m.shape_and_jac(q[2],q[3],m.SAMPLE_U)[0]
    seg_lengths=np.linalg.norm(np.diff(r,axis=0),axis=1)
    assert abs(np.sum(seg_lengths)/m.L-1)<.01
    c={'name':'no_switch_control','a0':-math.pi/2,'da':0.,'switch_s':.005}
    rows,geoms,s=j.simulate(q,c,par(),5e-6,.012,40)
    assert s['status']=='integrated'
    assert not s['flight_intervals_at_least_0p2ms']
    assert abs(rows[-1]['com_z_mm']-rows[0]['com_z_mm'])<.02
    assert not s['obstacle_crossed_sampled_geometry']
    c={'name':'hypothetical_rapid_switch','a0':-math.pi/2,'da':math.radians(162),'switch_s':.005}
    rows,geoms,s=j.simulate(q,c,par(),5e-6,.012,40)
    assert s['status']=='integrated'
    assert s['flight_intervals_at_least_0p2ms'],s
    assert not s['obstacle_crossed_sampled_geometry']
    print('PASS: resting equilibrium, friction-force bound screen, inextensible curve, no-switch control, actuation-induced detachment, collision screen')

if __name__=='__main__':main()
