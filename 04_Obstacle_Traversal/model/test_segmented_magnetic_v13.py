#!/usr/bin/env python3
"""v1.3 unit checks: dipole field and analytic conservative magnetic forces."""
import json
import numpy as np
from dataclasses import replace
from segmented_magnetic_v13 import MagneticParameters, MagneticallyActuatedStrip


def run():
    m=MagneticallyActuatedStrip()
    q=m.initially_straight(.002);q[:2]=[.0003,.002];q[2:]=np.linspace(-.4,.5,m.p.n)
    angle=.37
    U,Q,diag=m.magnetic_energy_force(q,angle)
    assert np.isfinite(U) and np.all(np.isfinite(Q))
    # Fundamental conservative force identity Q = -dU/dq (at fixed field angle)
    errors=[]
    for j in range(m.nd):
        h=1e-8 if j<2 else 2e-5
        qp=q.copy();qm=q.copy();qp[j]+=h;qm[j]-=h
        Up=m.magnetic_energy_force(qp,angle)[0]
        Um=m.magnetic_energy_force(qm,angle)[0]
        fd=-(Up-Um)/(2*h)
        scale=max(abs(Q[j]),abs(fd),1e-16)
        errors.append(abs(Q[j]-fd)/scale)
    assert max(errors)<1e-5, f'generalized magnetic force gradient error {max(errors)}'
    # Gradient B finite differences at points, checks signs/units of dipole.
    coords=np.array([[.0002,.0006],[-.0006,.0013],[.001,.003]])
    B,G=m.field_and_gradient(coords,angle)
    maxerr=0
    for j in range(2):
        d=np.zeros(2);d[j]=1e-7
        bp=m.field_and_gradient(coords+d,angle)[0]
        bm=m.field_and_gradient(coords-d,angle)[0]
        maxerr=max(maxerr,float(np.max(abs((bp-bm)/(2e-7)-G[:,:,j]))))
    assert maxerr<5e-7, f'field-gradient error={maxerr}'
    # Zero magnetization removes magnetic forces without changing mechanics.
    mzero=MagneticallyActuatedStrip(mp=replace(MagneticParameters(),magnetization_A_per_m=0.))
    Uz,Qz,_=mzero.magnetic_energy_force(q,angle)
    assert Uz==0 and np.all(Qz==0)
    # Segment lengths remain invariant under a short magnetic integration.
    s=np.r_[q.copy(),np.zeros(m.nd)]
    for k in range(12):
        s=m.rk4_magnetic(s,k*2e-7,2e-7,'no_switch',gravity=False,contact=False)
    nodes=m.configuration(s[:m.nd])[0]
    maxlink=float(np.max(abs(np.linalg.norm(np.diff(nodes,axis=0),axis=1)-m.p.link_length)))
    assert maxlink<1e-14
    print('PASS: 12-link magnetic actuation; point-dipole gradient; magnetic energy/force consistency; zero-magnetization limit; exact inextensibility')
    print(json.dumps({'max_relative_magnetic_generalized_force_gradient_error':max(errors),
                      'max_absolute_field_gradient_error_T_per_m':maxerr,
                      'max_link_length_error_m':maxlink,
                      'mean_field_mT':diag['mean_B_T']*1e3},indent=2))

if __name__=='__main__':run()
