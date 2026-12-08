#!/usr/bin/env python3
"""Hu S4A directional reference: planar dynamic extension, SI units."""
import argparse,json
from pathlib import Path
from dataclasses import replace
import numpy as np
from scipy.linalg import solve
from segmented_convergence_v20 import MeshStrip
from magnetization_patterns_v15 import initial_seeds

class Directional(MeshStrip):
    def __init__(self,n,mu=.35,damping=2e-11,kn=2000.):
        super().__init__(n,0.)
        self.p=replace(self.p,density=1860.,mu=mu,kn=kn*12/n,bending_damping=damping*n/12)
        self.pattern='harmonic_45'; self.material_angles=2*np.pi*(np.arange(n)+.5)/n+np.pi/4
    def commanded_angle(self,t,case):
        # Paper alpha clockwise, solver angle counterclockwise.
        return np.pi/2 if case=='no_switch' else -np.deg2rad(72.)
    def magnetic_energy_force(self,q,angle):
        d=q[2:]+self.material_angles-angle; c=self.moment_abs*.0165
        return -c*np.cos(d).sum(),np.r_[0.,0.,-c*np.sin(d)],{'mean_B_T':.0165,'magnetic_force_x_N':0.,'magnetic_force_z_N':0.}
    def rhs(self,state,angle):
        q,v=np.split(state,2)
        if not np.all(np.isfinite(state)) or np.max(abs(q[:2]))>1 or np.max(abs(v))>1e7: raise RuntimeError('Invalid numerical state; reduce dt')
        return np.r_[v,self.acceleration_ground(q,v,angle,stiction=False)[0]]

def initial(m):
    candidates=[]; seeds=initial_seeds(m)
    for sign in [-1,1]:seeds['C'+str(sign)]=np.r_[0.,m.p.radius,np.linspace(-sign*2.7,sign*2.7,m.p.n)]
    for name,seed in seeds.items():
        q,d=m.equilibrate(seed,field=np.pi/2,maxiter=1200)
        if d['equilibrium_gradient_norm_scaled']<1e-4 and m.self_contacts(q)['max_overlap_m']<5e-6:candidates.append((d['energy_J'],q,d,name))
    if not candidates:raise RuntimeError('No acceptable initial equilibrium')
    _,q,d,name=min(candidates,key=lambda r:r[0]);q[0]-=m.configuration(q)[0][:,0].mean();return q,d,name

def run(a):
    m=Directional(a.segments,a.mu,a.damping,a.kn);q,d,seed=initial(m);state=np.r_[q,np.zeros(m.nd)]
    out=Path(a.out);fig=Path(a.figures);out.mkdir(parents=True,exist_ok=True);fig.mkdir(parents=True,exist_ok=True)
    print('INITIAL',seed,d['equilibrium_gradient_norm_scaled'],flush=True)
    steps=int(np.ceil(a.duration/a.dt));dt=a.duration/steps;rows=[];poses=[];flights=[];start=None;imp=np.zeros(2);prev=None;angle=m.commanded_angle(0,a.case)
    for k in range(steps+1):
        t=k*dt;q,v=np.split(state,2);nodes,c,j,_=m.configuration(q,v);com=c.mean(0);vel=np.einsum('kci,i->kc',j,v).mean(0)
        Q,N,pen=m.ground_force(q,v);sc=m.self_contacts(q,v);gap=nodes[:,1].min()-m.p.radius;air=gap>5e-6 and N<1e-10
        if prev is not None:imp+=.5*(prev+Q[:2])*dt
        prev=Q[:2].copy()
        if air and start is None:start=dict(t_s=t,vx_m_s=float(vel[0]),vz_m_s=float(vel[1]),com_mm=(com*1000).tolist())
        if not air and start is not None:flights.append(dict(start,end_s=t));start=None
        rows.append([t,*list(com*1000),*vel,gap*1000,N,pen*1000,sc['max_overlap_m']*1000,*imp,m.p.radius*np.max(abs(np.diff(q[2:])))/m.p.link_length])
        if k%max(1,steps//400)==0 or k==steps:poses.append(dict(t_s=t,nodes_mm=(nodes*1000).tolist()))
        if k%max(1,steps//10)==0:print(f'{100*k/steps:.0f}% t={t*1000:.2f} ms COM={com*1000} mm',flush=True)
        if k==steps:break
        f=lambda s:m.rhs(s,angle);k1=f(state);k2=f(state+dt*k1/2);k3=f(state+dt*k2/2);k4=f(state+dt*k3);state+=dt*(k1+2*k2+2*k3+k4)/6
    if start is not None:flights.append(dict(start,end_s=None))
    r=np.array(rows);momentum=m.p.mass*r[-1,3:5];expected=imp-np.array([0,m.p.mass*m.p.gravity*a.duration]);
    summary=dict(model='Hu S4A planar dynamic extension, uniform field',case=a.case,n=a.segments,dt_s=dt,duration_s=a.duration,initial_seed=seed,initial_equilibrium=d,flight_intervals=flights,peak_com_rise_mm=float(r[:,2].max()-r[0,2]),final_dx_mm=float(r[-1,1]-r[0,1]),max_ground_penetration_mm=float(r[:,7].max()),max_self_overlap_mm=float(r[:,8].max()),peak_strain_proxy=float(r[:,11].max()),ground_impulse_Ns=imp.tolist(),momentum_balance_error_Ns=(momentum-expected).tolist(),obstacle_traversal=False,limitations=['Uncalibrated friction/contact/damping','No obstacle reaction in reference experiment','No experimental trajectory fit','Planar uniform field; not servo hardware'])
    (out/'v24_summary.json').write_text(json.dumps(summary,indent=2));(out/'v24_trajectory.json').write_text(json.dumps(poses));np.savetxt(out/'v24_trace.csv',r,delimiter=',',header='t_s,x_mm,z_mm,vx_m_s,vz_m_s,gap_mm,normal_N,penetration_mm,self_overlap_mm,Jx_Ns,Jz_Ns,strain_proxy',comments='')
    import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
    f,ax=plt.subplots(2,2,figsize=(11,7));ax[0,0].plot(r[:,0]*1000,r[:,1:3]);ax[0,0].legend(['x','z']);ax[0,0].set_ylabel('COM [mm]');ax[0,1].plot(r[:,0]*1000,r[:,3:5]);ax[0,1].legend(['vx','vz']);ax[0,1].set_ylabel('m/s');ax[1,0].plot(r[:,0]*1000,r[:,6]*1e6);ax[1,0].set_ylabel('Ground force [µN]');ax[1,1].plot(r[:,0]*1000,r[:,7:9]);ax[1,1].legend(['ground','self']);ax[1,1].set_ylabel('Overlap [mm]')
    for x in ax.flat:x.set_xlabel('Time [ms]');x.grid(alpha=.3)
    f.tight_layout();f.savefig(fig/'v24_diagnostics.png',dpi=150);plt.close(f)
    (fig/'v24_viewer.html').write_text('''<!doctype html><meta charset=utf-8><title>v2.4 directional jump</title><h2>Calculated directional jump (no obstacle)</h2><canvas id=c width=900 height=480 style="border:1px solid #aaa"></canvas><br><button id=b>Play / pause</button><input id=s type=range min=0 value=0><span id=t></span><script>const p='''+json.dumps(poses)+''';const ctx=c.getContext('2d');s.max=p.length-1;let play=false;const all=p.flatMap(f=>f.nodes_mm),xmin=Math.min(...all.map(q=>q[0]))-1,xmax=Math.max(...all.map(q=>q[0]))+1,zmax=Math.max(1,...all.map(q=>q[1]))+1,scale=Math.min(850/(xmax-xmin),420/zmax);function draw(){let f=p[+s.value];ctx.clearRect(0,0,900,480);ctx.strokeStyle='#777';ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(0,450);ctx.lineTo(900,450);ctx.stroke();ctx.strokeStyle='#2563eb';ctx.lineWidth=.185*scale;ctx.lineCap='round';ctx.beginPath();f.nodes_mm.forEach((q,i)=>ctx[i?'lineTo':'moveTo'](25+(q[0]-xmin)*scale,450-q[1]*scale));ctx.stroke();t.textContent=(f.t_s*1000).toFixed(2)+' ms';}s.oninput=draw;b.onclick=()=>play=!play;setInterval(()=>{if(play){s.value=(+s.value+1)%p.length;draw()}},30);draw();</script>''')
    print(json.dumps(summary,indent=2),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--segments',type=int,default=12);p.add_argument('--dt',type=float,default=4e-6);p.add_argument('--duration',type=float,default=.020);p.add_argument('--case',choices=['rapid_switch','no_switch'],default='rapid_switch');p.add_argument('--mu',type=float,default=.35);p.add_argument('--damping',type=float,default=2e-11);p.add_argument('--kn',type=float,default=2000.);p.add_argument('--out',required=True);p.add_argument('--figures',required=True);a=p.parse_args();run(a)
