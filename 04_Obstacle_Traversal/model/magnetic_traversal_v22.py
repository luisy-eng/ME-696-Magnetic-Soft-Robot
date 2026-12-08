#!/usr/bin/env python3
"""Quasi-static magnetic feedback equilibrium continuation; SI units."""
import argparse,json
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from magnetic_traversal_v21 import Transport,rectangle,H,W,B0
class Quasi(Transport):
    def __init__(self,n,h,limit):
        super().__init__(n,h,limit);self.scale=np.r_[.001,.001,np.ones(n)];self.fs=self.p.mass*self.p.gravity
    def evaluate(self,y,target,free=False):
        q=y*self.scale;p=self.p;nodes,c,j,_=self.configuration(q);com=c.mean(0);a=q[2:];m=self.moment_abs*np.column_stack((np.cos(a),np.sin(a)));dm=self.moment_abs*np.column_stack((-np.sin(a),np.cos(a)))
        force=p.mass*(25000*(target-com)+[0,p.gravity]);mx,mz=m.sum(0);
        if np.hypot(mx,mz)<1e-15: raise ValueError("Net moment too small for gradient controller")
        ab=np.linalg.solve(np.array([[mx,mz],[-mz,mx]]),force);ab*=min(1.,self.limit/max(np.linalg.norm(ab),1e-30));aa,bb=ab;G=np.array([[aa,bb],[bb,-aa]])
        B=np.array([B0,0])+(c-target)@G;F=m@G;Q=np.einsum('kci,kc->i',j,F);Q[2:]+=np.sum(dm*B,1);Q-=self.bending_gradient(q)+p.link_mass*p.gravity*j[:,1,:].sum(0)
        Q+=self.obstacle(q,np.zeros(self.nd))+self.self_contacts(q)['Q']
        if not free: Q+=self.ground_force(q,np.zeros(self.nd))[0]
        return Q*self.scale/(self.fs*.001),nodes,com,ab,B
    def residual(self,y,target):return self.evaluate(y,target)[0]
    def contact_residual(self,z,target):
        y=z[:self.nd];lam=z[self.nd:];q=y*self.scale;r,nodes,*_=self.evaluate(y,target,True);J=self.node_jacobians(q)
        r+= (J[:,1,:].T@lam)*self.scale/.001
        gap=(nodes[:,1]-self.p.radius)/.001
        # Rigid floor complementarity: gap >= 0, normal >= 0, gap*normal=0.
        return np.r_[r,np.sqrt(gap**2+lam**2)-gap-lam]
def run(a):
    m=Quasi(a.segments,a.hardening,a.gradient_limit);p=m.p;out=Path(a.out);fig=Path(a.figures);out.mkdir(parents=True,exist_ok=True);fig.mkdir(parents=True,exist_ok=True)
    floor=p.radius-p.gravity/25000;way=np.array([[-.0025,floor],[-.0025,.0032],[.0035,.0032],[.0035,floor]]);targets=np.vstack([np.linspace(x,z,a.steps,endpoint=False) for x,z in zip(way[:-1],way[1:])]+[way[-1:]])
    q=m.initially_straight(z0=p.radius-p.mass*p.gravity/(p.kn*2*p.n));q[0]=way[0,0]-p.length/2;y=q/m.scale;rows=[];poses=[];u=np.linspace(0,1,65)
    for i,target in enumerate(targets):
        seed=y.copy();seed[:2]+=(target-m.evaluate(y,target)[2])/.001;freefit=least_squares(lambda z:m.evaluate(z,target,True)[0],seed,xtol=1e-11,gtol=1e-11,ftol=1e-11,max_nfev=150); fn=m.evaluate(freefit.x,target,True)[1]
        if fn[:,1].min()>=p.radius and np.linalg.norm(freefit.fun,np.inf)<1e-5:
            fit=freefit;y=fit.x;err=np.linalg.norm(fit.fun,np.inf);eig=np.linalg.eigvalsh(-(fit.jac+fit.jac.T)/2).min()
        else:
            seed=freefit.x.copy();seed[1]+=(p.radius-fn[:,1].min())/.001
            fit=least_squares(m.contact_residual,np.r_[seed,np.ones(p.n+1)/(p.n+1)],args=(target,),xtol=1e-12,ftol=1e-12,gtol=1e-12,max_nfev=300,x_scale='jac');y=fit.x[:m.nd];err=np.linalg.norm(fit.fun,np.inf);eig=np.nan
        r,nodes,com,ab,B=m.evaluate(y,target,True);q=y*m.scale
        dense=(nodes[:-1,None,:]*(1-u[None,:,None])+nodes[1:,None,:]*u[None,:,None]).reshape(-1,2);gap=rectangle(dense)[0].min()-p.radius-p.link_length/128;overlap=m.self_contacts(q)['max_overlap_m'];floorpen=max(0,p.radius-nodes[:,1].min());strain=p.radius*np.max(np.abs(np.diff(q[2:])))/p.link_length
        rows.append([i,*target,*com,gap,overlap,floorpen,strain,np.linalg.norm(ab),np.linalg.norm(B,axis=1).max(),err,eig,*ab]);poses.append(nodes)
        if i%5==0 or i==len(targets)-1 or err>1e-5:print(f'STATE {i+1}/{len(targets)} residual={err:.2e} COM=({com[0]*1e3:.3f},{com[1]*1e3:.3f}) mm gap={gap*1e3:.4f} mm',flush=True)
        if err>1e-5:print('STOP: equilibrium residual exceeds tolerance',flush=True);break
    rows=np.array(rows);poses=np.array(poses);complete=len(rows)==len(targets);start=poses[0];end=poses[-1];step=np.linalg.norm(np.diff(poses,axis=0),axis=2).max(axis=1);interp_gap=np.min(np.minimum(rows[:-1,5],rows[1:,5])-step/2) if len(rows)>1 else -np.inf;landed=bool(np.max(np.abs(end[:,1]-p.radius))<5e-6)
    passed=bool(complete and start[:,0].max()+p.radius<0 and end[:,0].min()-p.radius>W and interp_gap>0 and rows[:,6].max()<1e-6 and rows[:,7].max()<5e-6 and rows[:,11].max()<1e-5 and landed)
    summary=dict(version='2.2',segments=p.n,hardening12=a.hardening,obstacle_height_mm=H*1e3,obstacle_width_mm=W*1e3,thickness_mm=p.thickness*1e3,states=len(rows),complete=complete,quasistatic_traversal_pass=passed,landed=landed,min_sampled_gap_mm=float(rows[:,5].min()*1e3),interpolated_gap_lower_bound_mm=float(interp_gap*1e3),max_self_overlap_mm=float(rows[:,6].max()*1e3),max_ground_penetration_mm=float(rows[:,7].max()*1e3),peak_strain_proxy=float(rows[:,8].max()),peak_gradient_T_m=float(rows[:,9].max()),peak_B_mT=float(rows[:,10].max()*1e3),max_scaled_residual=float(rows[:,11].max()),min_symmetric_closed_loop_stiffness=float(np.nanmin(rows[:,12])) if np.isfinite(rows[:,12]).any() else None,final_left_edge_mm=float((end[:,0].min()-p.radius)*1e3),hardware_validated=False,limitations=['Quasi-static equilibrium sequence, not time-integrated','Redesigned uniform magnetization; ideal feedback bias and gradient, not cube magnet','Rigid floor complementarity; obstacle penalty contact; clearance bound applies only to interpolated nodes','Uncalibrated material; no dynamic stability proof'])
    (out/'v22_summary.json').write_text(json.dumps(summary,indent=2));np.savetxt(out/'v22_trace.csv',rows,delimiter=',',header='state,target_x_m,target_z_m,com_x_m,com_z_m,obstacle_gap_lower_m,self_overlap_m,floor_penetration_m,strain,gradient_T_m,peak_B_T,residual,symmetric_stiffness_min,gradient_a_T_m,gradient_b_T_m',comments='')
    data=dict(times_s=rows[:,0].tolist(),nodes_mm=(poses*1e3).tolist(),obstacle_mm=[0,W*1e3,H*1e3],thickness_mm=p.thickness*1e3,summary=summary);(out/'v22_trajectory.json').write_text(json.dumps(data));template=Path(__file__).with_name('v21_viewer_template.html').read_text().replace('ME696 v2.1','ME696 v2.2').replace('Computed trajectory playback.','Computed quasi-static equilibrium sequence; index is not physical time.').replace("+' s'","+' state'");(fig/'v22_viewer.html').write_text(template.replace('/*DATA*/',json.dumps(data)))
    import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    f,ax=plt.subplots(1,2,figsize=(11,4));ax[0].add_patch(Rectangle((0,0),W*1e3,H*1e3,color='gray'));ax[0].axhline(0,color='k')
    for k in np.unique(np.linspace(0,len(poses)-1,7).astype(int)):ax[0].plot(*(poses[k].T*1e3),label=str(k))
    ax[0].set(aspect='equal',xlabel='x [mm]',ylabel='z [mm]',title='Computed equilibria');ax[0].legend(fontsize=7);ax[1].plot(rows[:,0],rows[:,5]*1e3,label='Obstacle gap lower bound');ax[1].plot(rows[:,0],rows[:,4]*1e3,label='COM height');ax[1].set(xlabel='Continuation state (not time)',ylabel='mm');ax[1].legend();f.tight_layout();f.savefig(fig/'v22_traversal.png',dpi=150);plt.close(f);print(json.dumps(summary,indent=2),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--segments',type=int,default=12);p.add_argument('--hardening',type=float,default=1.);p.add_argument('--gradient-limit',type=float,default=3.);p.add_argument('--steps',type=int,default=35);p.add_argument('--out',default='04_Obstacle_Traversal/results/v22_transport');p.add_argument('--figures',default='04_Obstacle_Traversal/figures/v22_transport');run(p.parse_args())
