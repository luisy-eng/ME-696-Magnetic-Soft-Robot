#!/usr/bin/env python3
"""Dynamic obstacle extension of v2.4; planar SI model, no robot waypoints."""
import argparse,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"model"))
from pathlib import Path
import numpy as np
from hu_directional_jump_v24 import Directional,initial

class ObstacleJump(Directional):
    field_T=.0165
    left=None
    def __init__(self,n=12,mu=.35,damping=2e-11,kn=2000.,width=.001,height=.00185):
        super().__init__(n,mu,damping,kn); self.width=width;self.height=height;self.u=np.linspace(0,1,17)
    def magnetic_energy_force(self,q,angle):
        if angle is None:return 0.,np.zeros(self.nd),{}
        d=q[2:]+self.material_angles-angle; c=self.moment_abs*self.field_T
        return -c*np.cos(d).sum(),np.r_[0.,0.,-c*np.sin(d)],{"mean_B_T":self.field_T,"magnetic_force_x_N":0.,"magnetic_force_z_N":0.}
    def distance(self,pts):
        half=np.array([self.width/2,self.height/2]);center=half+np.array([self.left,0]);delta=pts-center;d=np.abs(delta)-half;o=np.maximum(d,0);norm=np.linalg.norm(o,axis=1);sd=norm+np.minimum(d.max(1),0);normal=np.zeros_like(pts);k=norm>0;normal[k]=o[k]*np.sign(delta[k])/norm[k,None];i=np.flatnonzero(~k);j=np.argmax(d[i],axis=1);normal[i,j]=np.where(delta[i,j]>=0,1.,-1.);return sd,normal
    def obstacle(self,q,v,nodes=None,force=True):
        Q=np.zeros(self.nd);p=self.p
        if self.left is None:return Q,0.,np.inf
        if nodes is None:nodes=self.configuration(q)[0]
        # Skip narrow phase for forces when a separating axis exists.
        if force and (nodes[:,0].max()+p.radius<self.left or nodes[:,0].min()-p.radius>self.left+self.width or nodes[:,1].min()-p.radius>self.height):return Q,0.,np.inf
        u=self.u;pts=(nodes[:-1,None,:]*(1-u[None,:,None])+nodes[1:,None,:]*u[None,:,None]).reshape(-1,2);sd,n=self.distance(pts);dep=np.maximum(p.radius-sd,0);active=np.flatnonzero(dep>0)
        if force and len(active):
            i=active//len(u);s=u[active%len(u)];J=self.node_jacobians(q);jac=(1-s[:,None,None])*J[i]+s[:,None,None]*J[i+1];normal=n[active];vel=jac@v;tang=np.column_stack((-normal[:,1],normal[:,0]));weights=np.where((s==0)|(s==1),.5,1.)*2/(len(u)-1);N=weights*np.maximum(0,p.kn*dep[active]-p.cn*np.sum(normal*vel,1));F=N[:,None]*(normal-p.mu*np.tanh(np.sum(tang*vel,1)/p.slip_speed)[:,None]*tang);Q=np.einsum('kci,kc->i',jac,F)
        return Q,float(dep.max()),float(sd.min()-p.radius-p.link_length/32)
    def ground_force(self,q,v):
        Q,N,pen=super().ground_force(q,v);return Q+self.obstacle(q,v)[0],N,pen

def run(a):
    m=ObstacleJump(a.segments,a.mu,a.damping,a.kn,a.width_mm/1000,a.height_mm/1000);p=m.p;m.field_T=a.field_mt/1000; m.material_angles=(2*np.pi*(np.arange(a.segments)+.5)/a.segments if a.profile=="harmonic" else np.zeros(a.segments))+np.deg2rad(a.phase_deg);q,d,seed=initial(m);state=np.r_[q,np.zeros(m.nd)];m.left=m.configuration(q)[0][:,0].max()+p.radius+a.gap_mm/1000
    out=Path(a.out);fig=Path(a.figures);out.mkdir(parents=True,exist_ok=True);fig.mkdir(parents=True,exist_ok=True)
    steps=round(a.duration/a.dt);dt=a.duration/steps;rows=[];poses=[];cross=land=None;air_seen=False;imp=np.zeros(2);prev=None
    print('INITIAL',seed,'obstacle left mm',m.left*1000,flush=True)
    for k in range(steps+1):
        t=k*dt;q,v=np.split(state,2);nodes,c,j,_=m.configuration(q,v);com=c.mean(0);vel=(j@v).mean(0);Q,N,pen=m.ground_force(q,v);_,op,gap=m.obstacle(q,v,nodes,False);sc=m.self_contacts(q,v);right=bool(nodes[:,0].min()-p.radius>m.left+m.width);air=bool(nodes[:,1].min()-p.radius>5e-6 and N<1e-10)
        if prev is not None:imp+=dt*(Q[:2]+prev)/2
        prev=Q[:2].copy();air_seen|=air
        if right and cross is None:cross=t
        if air_seen and right and N>1e-10 and land is None:land=t
        rows.append([t,*com*1000,*vel,gap*1000,pen*1000,op*1000,sc['max_overlap_m']*1000,float(right),N,float(air),p.radius*np.max(abs(np.diff(q[2:])))/p.link_length])
        if k%max(1,steps//500)==0 or k==steps:poses.append(dict(t_s=t,nodes_mm=(nodes*1000).tolist()))
        if k%max(1,steps//10)==0:print(f'{100*k/steps:.0f}% t={t*1000:.2f} ms COM={com*1000} clearance={gap*1000:.3f} mm',flush=True)
        if k==steps:break
        off=a.field_off_ms/1000;sub=[dt] if not t<off<t+dt-1e-12 else [off-t,t+dt-off];tt=t
        for h in sub:
            angle=np.pi/2-np.deg2rad(a.switch_deg) if tt<off-1e-12 else None;f=lambda s:m.rhs(s,angle);k1=f(state);k2=f(state+h*k1/2);k3=f(state+h*k2/2);k4=f(state+h*k3);state+=h*(k1+2*k2+2*k3+k4)/6;tt+=h
    r=np.array(rows);summary=dict(model='Hu S4A dynamic obstacle extension',segments=a.segments,dt_s=dt,duration_s=a.duration,obstacle_mm=[m.left*1000,a.width_mm,a.height_mm],field_off_ms=a.field_off_ms,initial_gap_mm=a.gap_mm,peak_com_rise_mm=float(r[:,2].max()-r[0,2]),final_dx_mm=float(r[-1,1]-r[0,1]),sampled_clearance_lower_bound_mm=float(r[:,5].min()),peak_ground_penetration_mm=float(r[:,6].max()),peak_obstacle_penetration_mm=float(r[:,7].max()),peak_self_overlap_mm=float(r[:,8].max()),first_full_crossing_s=cross,far_side_ground_contact_s=land,final_entirely_beyond=bool(r[-1,9]),final_com_speed_m_s=float(np.linalg.norm(r[-1,3:5])),peak_strain_proxy=float(r[:,12].max()),sampled_crossing_and_landing=bool(cross is not None and land is not None and r[-1,9] and r[:,5].min()>0),certified=False,limitations=['Uncalibrated contact and damping; high strain','Spatial clearance bound only at sampled times','No mesh/time convergence or settling verification','Uniform field, not supplied servo hardware'])
    summary.update(field_mt=a.field_mt,phase_deg=a.phase_deg,switch_deg=a.switch_deg,profile=a.profile,mu=a.mu,robot_width_mm=p.width*1000,robot_thickness_mm=p.thickness*1000)
    (out/'v25_summary.json').write_text(json.dumps(summary,indent=2));(out/'v25_trajectory.json').write_text(json.dumps(poses));np.savetxt(out/'v25_trace.csv',r,delimiter=',',header='t_s,x_mm,z_mm,vx_m_s,vz_m_s,clearance_lower_mm,ground_pen_mm,obstacle_pen_mm,self_overlap_mm,entirely_beyond,normal_N,airborne,strain_proxy',comments='')
    import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    f,ax=plt.subplots(1,2,figsize=(11,4));ax[0].add_patch(Rectangle((m.left*1000,0),a.width_mm,a.height_mm,color='gray'));ax[0].axhline(0,color='k')
    for k in np.linspace(0,len(poses)-1,9).astype(int):ax[0].plot(*np.array(poses[k]['nodes_mm']).T,label=f"{poses[k]['t_s']*1000:.0f} ms")
    ax[0].set(aspect='equal',xlabel='x [mm]',ylabel='z [mm]');ax[0].legend(fontsize=7);ax[1].plot(r[:,0]*1000,r[:,5],label='Clearance lower bound');ax[1].plot(r[:,0]*1000,r[:,2],label='COM height');ax[1].axhline(0,color='k');ax[1].set(xlabel='Time [ms]',ylabel='mm');ax[1].legend();f.tight_layout();f.savefig(fig/'v25_traversal.png',dpi=150);plt.close(f)
    html='''<!doctype html><meta charset=utf-8><title>v2.5</title><h2>Calculated directional jump with obstacle</h2><canvas id=c width=900 height=480 style="border:1px solid #aaa"></canvas><br><button id=b>Play / pause</button><input id=s type=range min=0 value=0><span id=t></span><script>const p=POSES,ob=OB;const ctx=c.getContext('2d');s.max=p.length-1;let play=false;const all=p.flatMap(f=>f.nodes_mm),xmin=Math.min(ob[0],...all.map(q=>q[0]))-1,xmax=Math.max(ob[0]+ob[1],...all.map(q=>q[0]))+1,zmax=Math.max(ob[2],...all.map(q=>q[1]))+1,scale=Math.min(850/(xmax-xmin),420/zmax);function draw(){let f=p[+s.value];ctx.clearRect(0,0,900,480);ctx.fillStyle='#999';ctx.fillRect(25+(ob[0]-xmin)*scale,450-ob[2]*scale,ob[1]*scale,ob[2]*scale);ctx.strokeStyle='#777';ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(0,450);ctx.lineTo(900,450);ctx.stroke();ctx.strokeStyle='#2563eb';ctx.lineWidth=.185*scale;ctx.lineCap='round';ctx.beginPath();f.nodes_mm.forEach((q,i)=>ctx[i?'lineTo':'moveTo'](25+(q[0]-xmin)*scale,450-q[1]*scale));ctx.stroke();t.textContent=(f.t_s*1000).toFixed(2)+' ms';}s.oninput=draw;b.onclick=()=>play=!play;setInterval(()=>{if(play){s.value=(+s.value+1)%p.length;draw()}},30);draw();</script>''';(fig/'v25_viewer.html').write_text(html.replace('POSES',json.dumps(poses)).replace('OB',json.dumps(summary['obstacle_mm'])));print(json.dumps(summary,indent=2),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name,typ,default in [('segments',int,12),('dt',float,4e-6),('duration',float,.1),('mu',float,.35),('damping',float,2e-11),('kn',float,2000),('width-mm',float,1),('height-mm',float,1.85),('gap-mm',float,1.1),('field-off-ms',float,37)]:p.add_argument('--'+name,type=typ,default=default)
    p.add_argument('--field-mt',type=float,default=16.5);p.add_argument('--phase-deg',type=float,default=45);p.add_argument('--switch-deg',type=float,default=162);p.add_argument('--profile',choices=['harmonic','uniform'],default='harmonic');p.add_argument('--out',required=True);p.add_argument('--figures',required=True);a=p.parse_args();assert a.segments>=4 and min(a.dt,a.duration,a.width_mm,a.height_mm,a.gap_mm)>0;run(a)
