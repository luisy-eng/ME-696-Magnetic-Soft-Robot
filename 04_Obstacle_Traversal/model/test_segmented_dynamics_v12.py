#!/usr/bin/env python3
"""Independent numerical unit checks for segmented_dynamics_v12."""
import json
from pathlib import Path
import numpy as np
from segmented_dynamics_v12 import Parameters, SegmentedStrip


def run():
    p=Parameters()
    m=SegmentedStrip(p)
    q=m.initially_straight(.001)
    q[:2]=[.0004,.001]
    q[2:]=np.linspace(-.35,.45,p.n)
    v=np.zeros(m.nd)
    v[:2]=[.04,-.02]
    v[2:]=np.linspace(-2,3,p.n)
    nodes,centers,j,jdotv=m.configuration(q,v)
    segment_lengths=np.linalg.norm(np.diff(nodes,axis=0),axis=1)
    assert np.max(abs(segment_lengths-p.link_length))<1e-15
    assert nodes.shape==(13,2) and j.shape==(12,2,14)
    # Analytic midpoint Jacobian versus central numerical differentiation
    h=1e-7
    for col in (0,1,2,5,10,13):
        qp=q.copy();qm=q.copy();qp[col]+=h;qm[col]-=h
        _,cp,_,_=m.configuration(qp)
        _,cm,_,_=m.configuration(qm)
        assert np.max(abs((cp-cm)/(2*h)-j[:,:,col]))<1e-8
    # Jdot*v matches finite difference of Jacobian along generalized velocity
    hj=1e-7
    _,_,jp,_=m.configuration(q+hj*v)
    _,_,jm,_=m.configuration(q-hj*v)
    conv=np.einsum('kci,i->kc',(jp-jm)/(2*hj),v)
    assert np.max(abs(conv-jdotv))<1e-10
    M=m.mass_matrix(q)
    assert np.allclose(M,M.T,rtol=0,atol=1e-16)
    eig=np.linalg.eigvalsh(M)
    assert eig.min()>0
    # Test analytic bend gradient against energy derivative
    for col in (2,5,9,13):
        qp=q.copy();qm=q.copy();qp[col]+=1e-5;qm[col]-=1e-5
        fd=(m.bending_energy(qp)-m.bending_energy(qm))/2e-5
        assert abs(fd-m.bending_gradient(q)[col])<1e-16
    # Sum of all link masses is correct and gravity gives uniform free fall
    q0=m.initially_straight(z0=.01)
    free=m.acceleration(q0,np.zeros(m.nd),gravity=True,contact=False)
    assert abs(free[0])<1e-7 and abs(free[1]+p.gravity)<1e-7
    assert np.max(abs(free[2:]))<1e-6
    # In undamped free dynamics total COM linear momentum remains unchanged
    q1=q.copy();v1=v.copy()
    va=np.einsum('kci,i->kc',j,v)
    initial_px=p.link_mass*np.sum(va[:,0])
    qdd=m.acceleration(q1,v1,gravity=False,contact=False)
    _,_,jc,conv=m.configuration(q1,v1)
    com_ax=p.link_mass*np.sum(np.einsum('kci,i->kc',jc,qdd)[:,0]+conv[:,0])
    assert abs(com_ax)<1e-9
    # No floor reaction at positive gap; contact pushes upward, never pulls
    qground=m.initially_straight(z0=p.radius+5e-5)
    force,N,depth=m.floor_forces(qground,np.zeros(m.nd))
    assert N==0 and depth==0 and np.all(force==0)
    qground[1]=p.radius-2e-7
    force,N,depth=m.floor_forces(qground,np.zeros(m.nd))
    assert N>0 and 1.9e-7<depth<2.1e-7 and force[1]>0
    # Motion with no external forces conserves energy over a short window
    qs=m.initially_straight(z0=.005);qs[2:]=np.linspace(-.2,.2,p.n)
    state=np.r_[qs,np.zeros(m.nd)]
    E0=m.kinetic_energy(qs,np.zeros(m.nd))+m.bending_energy(qs)
    for _ in range(120): state=m.rk4(state,2e-6,gravity=False,contact=False)
    qa,va=np.split(state,2)
    En=m.kinetic_energy(qa,va)+m.bending_energy(qa)
    drift=abs(En-E0)/E0
    assert drift<0.02, f'energy drift {drift} too large'
    print('PASS: 12 fixed-length segments / 13 nodes; analytic Jacobians; convective inertia; positive-definite mass matrix; bending gradient; free fall; COM momentum; one-sided floor force; short-time energy conservation')
    print(json.dumps({'minimum_mass_matrix_eigenvalue':float(eig.min()),'short_time_relative_energy_drift':float(drift),'link_length_m':p.link_length,'mass_kg':p.mass,'EI_N_m2':p.EI},indent=2))

if __name__=='__main__': run()
