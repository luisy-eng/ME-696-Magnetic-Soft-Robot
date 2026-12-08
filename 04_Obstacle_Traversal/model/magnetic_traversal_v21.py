#!/usr/bin/env python3
"""Ideal bias/gradient magnetic transport, redesigned uniform magnetization, SI units."""
import argparse,json
from pathlib import Path
import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import solve
from segmented_convergence_v20 import MeshStrip
H=.00185; W=.001; B0=.020
T=np.array([0,.08,.24,.32,.48,.60]); X=np.array([-.0025,-.0025,.0035,.0035,.0035,.0035]); Z=np.array([0,.0032,.0032,0,0,0])
def reference(t,r):
    k=int(np.clip(np.searchsorted(T,t)-1,0,len(T)-2)); dt=T[k+1]-T[k]; u=np.clip((t-T[k])/dt,0,1); d=np.array([X[k+1]-X[k],Z[k+1]-Z[k]])
    return np.array([X[k],Z[k]+r])+d*(10*u**3-15*u**4+6*u**5),d*(30*u**2-60*u**3+30*u**4)/dt,d*(60*u-180*u**2+120*u**3)/dt**2

def rectangle(pts):
    center=np.array([W/2,H/2]); d=np.abs(pts-center)-center; out=np.maximum(d,0); norm=np.linalg.norm(out,axis=1); sd=norm+np.minimum(d.max(1),0); normal=np.zeros_like(pts); k=norm>0
    normal[k]=out[k]*np.sign(pts[k]-center)/norm[k,None]; i=np.flatnonzero(~k); j=np.argmax(d[i],axis=1); normal[i,j]=np.where(pts[i,j]>=center[j],1.,-1.)
    return sd,normal

class Transport(MeshStrip):
    def __init__(self,n,h=1.,limit=3.):
        super().__init__(n,h); self.material_angles=np.zeros(n); self.limit=limit
    def magnetic(self,q,v,t,c,j):
        p=self.p; a=q[2:]; m=self.moment_abs*np.column_stack((np.cos(a),np.sin(a))); dm=self.moment_abs*np.column_stack((-np.sin(a),np.cos(a))); target,vt,at=reference(t,p.radius)
        ramp=lambda u: np.clip(u,0,1)**2*(3-2*np.clip(u,0,1))
        force=p.mass*(at+100*(vt-(j@v).mean(0))+2500*(target-c.mean(0))+[0,p.gravity])*ramp(t/.015)*ramp((.48-t)/.06)
        mx,mz=m.sum(0); A=np.array([[mx,mz],[-mz,mx]]); ab=np.linalg.solve(A+1e-30*np.eye(2),force); ab*=min(1.,self.limit/max(np.linalg.norm(ab),1e-30)); aa,bb=ab; G=np.array([[aa,bb],[bb,-aa]])
        B=np.array([B0,0])+(c-target)@G; F=m@G; Q=np.einsum('kci,kc->i',j,F);Q[2:]+=np.sum(dm*B,1)
        return Q,ab,B,F.sum(0)
    def ground_force(self,q,v):
        p=self.p; pts,j=self.contact_samples(q,v); vel=j@v; depth=np.maximum(p.radius-pts[:,1],0); weights=np.ones(len(pts)); weights[[0,p.n]]=.5
        N=weights*np.where(depth>0,np.maximum(0,p.kn*depth-p.cn*vel[:,1]),0); F=np.column_stack((-p.mu*N*np.tanh(vel[:,0]/p.slip_speed),N)); return np.einsum("sci,sc->i",j,F),float(N.sum()),float(depth.max())
    def obstacle(self,q,v):
        pts,j=self.contact_samples(q,v); sd,n=rectangle(pts); depth=np.maximum(self.p.radius-sd,0); vel=j@v; N=np.where(depth>0,np.maximum(0,self.p.kn*depth-self.p.cn*np.sum(n*vel,1)),0); tangent=np.column_stack((-n[:,1],n[:,0])); F=N[:,None]*(n-self.p.mu*np.tanh(np.sum(tangent*vel,1)/self.p.slip_speed)[:,None]*tangent)
        return np.einsum('sci,sc->i',j,F)
    def rhs_transport(self,t,y):
        q,v=np.split(y,2); p=self.p; _,c,j,jdv=self.configuration(q,v); M=p.link_mass*np.einsum('kci,kcj->ij',j,j);M[2:,2:]+=p.link_inertia*np.eye(p.n)
        f=-p.link_mass*np.einsum('kci,kc->i',j,jdv)-self.bending_gradient(q)-p.link_mass*p.gravity*j[:,1,:].sum(0);dd=np.diff(v[2:]); f[2:-1]+=p.bending_damping*dd; f[3:]-=p.bending_damping*dd
        f+=self.magnetic(q,v,t,c,j)[0]+self.ground_force(q,v)[0]+self.obstacle(q,v)+self.self_contacts(q,v)['Q']
        return np.r_[v,solve(M,f,assume_a='pos',check_finite=False)]

def run(a):
    m=Transport(a.segments,a.hardening,a.gradient_limit);p=m.p;n=p.n;q=m.initially_straight(z0=p.radius-p.mass*p.gravity/(p.kn*(2*n)));q[0]=X[0]-p.length/2
    scale=np.r_[.001,.001,np.ones(n),.1,.1,np.ones(n)*100]; y0=np.r_[q,np.zeros(m.nd)]/scale
    sol=solve_ivp(lambda t,y:m.rhs_transport(t,y*scale)/scale,(0,T[-1]),y0,method='BDF',rtol=a.rtol,atol=a.rtol*.01,max_step=a.max_step,dense_output=True)
    if not sol.success:raise RuntimeError(sol.message)
    ts=np.unique(np.r_[np.linspace(0,T[-1],3001),sol.t]); rows=[]; poses=[];u=np.linspace(0,1,33)
    for t,y in zip(ts,sol.sol(ts).T*scale):
        q,v=np.split(y,2);nodes,c,j,_=m.configuration(q,v);_,ab,B,_=m.magnetic(q,v,t,c,j);dense=(nodes[:-1,None,:]*(1-u[None,:,None])+nodes[1:,None,:]*u[None,:,None]).reshape(-1,2)
        gap=rectangle(dense)[0].min()-p.radius-p.link_length/64; overlap=m.self_contacts(q)['max_overlap_m']; strain=p.radius*np.max(np.abs(np.diff(q[2:])))/p.link_length;floor=max(0,p.radius-nodes[:,1].min());speed=np.max(np.linalg.norm(m.node_jacobians(q)@v,axis=1));rows.append([t,*c.mean(0),gap,overlap,strain,*ab,np.linalg.norm(B,axis=1).max(),floor,speed]);poses.append(nodes)
    rows=np.array(rows);poses=np.array(poses);final=poses[-1];start=poses[0]; settled=bool(rows[ts>=.55,-1].max()<.002 and np.max(np.abs(poses[ts>=.55,:,1]-p.radius))<.0001)
    passed=bool(start[:,0].max()+p.radius<0 and final[:,0].min()-p.radius>W and rows[:,3].min()>0 and rows[:,4].max()<1e-6 and rows[:,9].max()<5e-6 and settled)
    summary=dict(version='2.1',segments=n,hardening12=a.hardening,magnetization='redesigned uniform tangent; NOT supplied harmonic sample',obstacle_height_mm=H*1000,obstacle_width_mm=W*1000,thickness_mm=p.thickness*1000,rtol=a.rtol,max_step_s=a.max_step,solver_steps=len(sol.t),sampled_min_obstacle_gap_lower_bound_mm=rows[:,3].min()*1000,maximum_self_overlap_mm=rows[:,4].max()*1000,peak_strain_proxy=rows[:,5].max(),peak_gradient_T_m=np.linalg.norm(rows[:,6:8],axis=1).max(),peak_field_mT=rows[:,8].max()*1000,peak_floor_penetration_mm=rows[:,9].max()*1000,final_left_edge_mm=(final[:,0].min()-p.radius)*1000,settled=settled,sampled_traversal_pass=passed,hardware_validated=False,limitations=['Ideal independent magnetic bias/gradient, not cube magnet','Uncalibrated material and magnetic properties','Planar model, sampled time clearance not continuous-time proof'])
    out=Path(a.out);fig=Path(a.figures);out.mkdir(parents=True,exist_ok=True);fig.mkdir(parents=True,exist_ok=True);(out/'v21_summary.json').write_text(json.dumps(summary,indent=2));np.savetxt(out/'v21_trace.csv',rows,delimiter=',',header='t_s,com_x_m,com_z_m,obstacle_gap_lower_m,self_overlap_m,strain,gradient_a_T_m,gradient_b_T_m,peak_B_T,floor_penetration_m,max_node_speed_m_s',comments='')
    idx=np.unique(np.searchsorted(ts,np.linspace(0,ts[-1],181)).clip(0,len(ts)-1));data=dict(times_s=ts[idx].tolist(),nodes_mm=(poses[idx]*1000).tolist(),obstacle_mm=[0,W*1000,H*1000],thickness_mm=p.thickness*1000,summary=summary);(out/'v21_trajectory.json').write_text(json.dumps(data))
    import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    f,ax=plt.subplots(1,2,figsize=(11,4));ax[0].add_patch(Rectangle((0,0),W*1000,H*1000,color='gray'));ax[0].axhline(0,color='k')
    for k in np.searchsorted(ts,T).clip(0,len(ts)-1):ax[0].plot(*(poses[k].T*1000),label=f'{ts[k]:.2f}s')
    ax[0].set(aspect='equal',xlabel='x [mm]',ylabel='z [mm]',title='Computed poses');ax[0].legend(fontsize=7);ax[1].plot(ts,rows[:,3]*1000,label='Obstacle gap lower bound');ax[1].plot(ts,rows[:,2]*1000,label='COM height');ax[1].set(xlabel='Time [s]',ylabel='mm');ax[1].legend();f.tight_layout();f.savefig(fig/'v21_traversal.png',dpi=150);plt.close(f)
    (fig/'v21_viewer.html').write_text(Path(__file__).with_name('v21_viewer_template.html').read_text().replace('/*DATA*/',json.dumps(data)));print(json.dumps(summary,indent=2),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--segments',type=int,default=12);p.add_argument('--hardening',type=float,default=1.);p.add_argument('--gradient-limit',type=float,default=3.);p.add_argument('--rtol',type=float,default=2e-5);p.add_argument('--max-step',type=float,default=.0005);p.add_argument('--out',default='04_Obstacle_Traversal/results/v21_transport');p.add_argument('--figures',default='04_Obstacle_Traversal/figures/v21_transport');run(p.parse_args())
