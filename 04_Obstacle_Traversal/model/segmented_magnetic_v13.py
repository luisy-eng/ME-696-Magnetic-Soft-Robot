#!/usr/bin/env python3
"""ME696 v1.3: distributed magnetization + magnetic-force verification on v1.2 links.

This stage verifies magnetic generalized forces and integrates SHORT free-space
actuation transients. It does NOT certify equilibrated takeoff, impact, friction,
or traversal. SI units. Magnetic-field model: centered rotating point dipole.
"""
import argparse
import csv
import json
import math
from pathlib import Path
from dataclasses import dataclass
import numpy as np
from scipy.linalg import solve
from _segmented_dynamics_v12_reference import Parameters, SegmentedStrip

MU0 = 4e-7*math.pi

@dataclass(frozen=True)
class MagneticParameters:
    magnetization_A_per_m: float = 62000.0  # assumed, not measured spatial pattern
    magnet_moment_Am2: float = 7.9          # approximate N52 19.05 mm cube dipole
    magnet_center_z_m: float = -0.04102     # nominal center-to-robot-plane separation
    magnet_center_x_m: float = 0.0
    initial_field_angle_deg: float = -90.0
    field_change_deg: float = 162.0
    switch_duration_s: float = 0.001       # hypothetical, NOT INJORA servo capability
    # Per-link magnetization sign; +1 uniform aligned, -1 reversed.
    # Real magnetic-particle alignment requires independent characterization.
    polarity: str = 'uniform'

class MagneticallyActuatedStrip(SegmentedStrip):
    def __init__(self,p=Parameters(),mp=MagneticParameters()):
        super().__init__(p)
        self.mp=mp
        if mp.polarity not in ('uniform','alternating'):
            raise ValueError('polarity must be uniform or alternating')
        self.signs=np.ones(p.n) if mp.polarity=='uniform' else np.where(np.arange(p.n)%2==0,1.,-1.)
        self.magnitudes=self.signs*(mp.magnetization_A_per_m*p.width*p.thickness*p.link_length)

    def field_and_gradient(self,centers,field_angle_rad):
        """B[k,i], grad[k,i,j]= dB_i/dposition_j, analytic dipole."""
        c=np.asarray(centers,dtype=float)
        rv=c-np.array([self.mp.magnet_center_x_m,self.mp.magnet_center_z_m])
        r=np.linalg.norm(rv,axis=1)
        if np.any(r<1e-5): raise ValueError('magnet point dipole singularity')
        dip=self.mp.magnet_moment_Am2*np.array([math.cos(field_angle_rad),math.sin(field_angle_rad)])
        s=rv@dip
        fac=MU0/(4*math.pi)
        B=fac*(3*rv*s[:,None]/r[:,None]**5-dip/r[:,None]**3)
        I=np.eye(2)
        grad=fac*(3*I[None,:,:]*s[:,None,None]/r[:,None,None]**5 +
             3*rv[:,:,None]*dip[None,None,:]/r[:,None,None]**5 +
             3*dip[None,:,None]*rv[:,None,:]/r[:,None,None]**5 -
             15*rv[:,:,None]*rv[:,None,:]*s[:,None,None]/r[:,None,None]**7)
        return B,grad

    def commanded_angle(self,t,case):
        base=math.radians(self.mp.initial_field_angle_deg)
        if case=='no_switch': return base
        if case=='rapid_switch':
            rate=min(max(t/self.mp.switch_duration_s,0.),1.)
        elif case=='servo_rate':
            rate=min(max(t/((self.mp.field_change_deg/360.)*(60./14.742)),0.),1.)
        else: raise ValueError('case must be no_switch, rapid_switch, servo_rate')
        return base+math.radians(self.mp.field_change_deg)*rate

    def magnetic_energy_force(self,q,field_angle_rad):
        nodes,centers,j,_=self.configuration(q)
        th=q[2:]
        e=np.column_stack((np.cos(th),np.sin(th)))
        ep=np.column_stack((-np.sin(th),np.cos(th)))
        moment=self.magnitudes[:,None]*e
        dmoment=self.magnitudes[:,None]*ep
        B,grad=self.field_and_gradient(centers,field_angle_rad)
        U=-float(np.sum(moment*B))
        # derivative U/dcenter = - grad(B)^T * moment; force = opposite gradient.
        F=np.einsum('kij,ki->kj',grad,moment)
        direct_torque=np.einsum('ki,ki->k',dmoment,B)
        Q=np.einsum('kci,kc->i',j,F)
        Q[2:]+=direct_torque
        return U,Q,dict(mean_B_T=float(np.mean(np.linalg.norm(B,axis=1))),
                        total_force_x_N=float(np.sum(F[:,0])),total_force_z_N=float(np.sum(F[:,1])),
                        net_segment_torque_Nm=float(np.sum(direct_torque)))

    def acceleration_magnetic(self,q,v,field_angle_rad,gravity=True,contact=False):
        # Copy v1.2 correct inertia and convective forcing; add magnetic Q.
        p=self.p
        _,_,jc,jdotv=self.configuration(q,v)
        M=p.link_mass*np.einsum('kci,kcj->ij',jc,jc)
        M[2:,2:]+=p.link_inertia*np.eye(p.n)
        f=-p.link_mass*np.einsum('kci,kc->i',jc,jdotv)
        f-=self.bending_gradient(q)
        if gravity: f-=p.link_mass*p.gravity*np.sum(jc[:,1,:],axis=0)
        if p.bending_damping:
            dd=np.diff(v[2:]); f[2:-1]+=p.bending_damping*dd; f[3:]-=p.bending_damping*dd
        _,Q,_=self.magnetic_energy_force(q,field_angle_rad)
        f+=Q
        if contact:
            fc,_,_=self.floor_forces(q,v)
            f+=fc
        return solve(M,f,assume_a='pos',check_finite=False)

    def rk4_magnetic(self,state,t,dt,case,gravity=True,contact=False):
        def rhs(s,tt):
            q,v=np.split(s,2)
            a=self.acceleration_magnetic(q,v,self.commanded_angle(tt,case),gravity,contact)
            return np.r_[v,a]
        k1=rhs(state,t)
        k2=rhs(state+dt*.5*k1,t+dt*.5)
        k3=rhs(state+dt*.5*k2,t+dt*.5)
        k4=rhs(state+dt*k3,t+dt)
        return state+dt*(k1+2*k2+2*k3+k4)/6


def demo(out,figures,dt=5e-7,duration=2e-4,field_switch_s=0.001):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out=Path(out); figures=Path(figures);out.mkdir(parents=True,exist_ok=True);figures.mkdir(parents=True,exist_ok=True)
    mp=MagneticParameters(switch_duration_s=field_switch_s)
    model=MagneticallyActuatedStrip(mp=mp)
    q=model.initially_straight(z0=.002)
    q[2:]=np.linspace(-.4,.4,model.p.n)
    n=round(duration/dt)
    if n<1: raise ValueError('duration/dt must exceed 1')
    allrows=[]; summary={'version':'1.3','n_segments':model.p.n,'magnetization_pattern':'assumed uniform tangent-aligned',
        'ground_contact_enabled':False,'pre_equilibrated':False,'obstacle_traversal_demonstrated':False,
        'launch_demonstrated':False,'assumptions':['dipole far-field approximation','uniform tangent-aligned segment magnetization','unmeasured magnetic moment','hypothetical rapid switch timing','no contact in integration']}
    cases=('no_switch','rapid_switch','servo_rate')
    fig,axes=plt.subplots(1,2,figsize=(11,4))
    for case in cases:
        state=np.r_[q.copy(),np.zeros(model.nd)]
        times=[]; xcom=[]; zcom=[]; zmax=[]; E=[]; samples=[]
        for i in range(n+1):
            t=i*dt
            if i%max(1,n//120)==0 or i==n:
                qi,vi=np.split(state,2)
                nodes,centers,_,_=model.configuration(qi)
                U,Q,diag=model.magnetic_energy_force(qi,model.commanded_angle(t,case))
                times.append(t); xcom.append(float(np.mean(centers[:,0])));zcom.append(float(np.mean(centers[:,1])));zmax.append(float(np.max(nodes[:,1]+model.p.radius)))
                E.append(U)
                allrows.append([case,t,math.degrees(model.commanded_angle(t,case)),xcom[-1],zcom[-1],zmax[-1],U,diag['mean_B_T']])
                if i in [0,n//2,n]: samples.append((t,nodes.copy()))
            if i<n:
                state=model.rk4_magnetic(state,t,dt,case,gravity=True,contact=False)
                if not np.all(np.isfinite(state)) or np.max(np.abs(state[2:model.nd]))>1e4:
                    raise RuntimeError(f'Unstable integration for {case} at t={t}. Reduce --dt.')
        summary[case]={'last_time_s':float(n*dt),'delta_com_x_mm':(xcom[-1]-xcom[0])*1e3,
                       'delta_com_z_mm':(zcom[-1]-zcom[0])*1e3,'max_upper_surface_mm':max(zmax)*1e3,
                       'first_magnetic_energy_J':E[0],'last_magnetic_energy_J':E[-1]}
        axes[0].plot(np.array(times)*1e3,(np.array(zcom)-zcom[0])*1e3,label=case)
        axes[1].plot(np.array(times)*1e3,(np.array(xcom)-xcom[0])*1e3,label=case)
    axes[0].set(xlabel='time [ms]',ylabel='COM Δz [mm]',title='Free-space magnetic response (NOT takeoff)')
    axes[1].set(xlabel='time [ms]',ylabel='COM Δx [mm]',title='Free-space magnetic response (NOT locomotion)')
    for ax in axes: ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.tight_layout();fig.savefig(figures/'v13_magnetic_response.png',dpi=160);plt.close(fig)
    with (out/'v13_trace.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['case','time_s','field_angle_deg','COM_x_m','COM_z_m','max_upper_surface_m','magnetic_energy_J','mean_B_T']);w.writerows(allrows)
    (out/'v13_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))
    return summary

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',default='04_Obstacle_Traversal/results/v13_magnetic')
    ap.add_argument('--figures',default='04_Obstacle_Traversal/figures/v13_magnetic')
    ap.add_argument('--dt',type=float,default=5e-7)
    ap.add_argument('--duration',type=float,default=2e-4)
    ap.add_argument('--fast-switch-s',type=float,default=.001)
    a=ap.parse_args(); demo(a.out,a.figures,a.dt,a.duration,a.fast_switch_s)
