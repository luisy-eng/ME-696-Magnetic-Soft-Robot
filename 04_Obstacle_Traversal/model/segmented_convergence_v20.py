#!/usr/bin/env python3
"""Static mesh and constitutive sensitivity, with optional short dynamics. SI units."""
import argparse,csv,json,math
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
from segmented_contact_equilibrium_v19 import ContactEquilibratedStrip,static_audit
from segmented_impact_v17 import equilibrium_from_v16_geometry,json_safe
from segmented_selfcontact_v18 import sim
from _segmented_dynamics_v12_reference import Parameters
from segmented_magnetic_v13 import MagneticParameters

class MeshStrip(ContactEquilibratedStrip):
    def __init__(self,n,hardening12=0.):
        r=n/12
        super().__init__(Parameters(n=n,kn=2000/r,cn=.005/r,bending_damping=2e-11*r),MagneticParameters(), 'harmonic_minus90',1500.,.001,hardening=hardening12*r*r)
        self.hardening12=hardening12
        # fixed physical material gap between segment intervals, equal to v1.9 at N=12
        i,j=np.triu_indices(n,k=2)
        keep=(j-i-1)*self.p.link_length >= self.p.length/12-1e-12
        self.ii=i[keep];self.jj=j[keep]
    def self_contacts(self,q,v=None,with_force=True):
        nodes,_,_,_=self.configuration(q);i,j=self.ii,self.jj
        a,b,c,d=nodes[i],nodes[i+1],nodes[j],nodes[j+1]
        u=b-a;w=d-c;delta=a-c
        A=np.sum(u*u,1);B=np.sum(u*w,1);C=np.sum(w*w,1);D=np.sum(u*delta,1);E=np.sum(w*delta,1)
        zero=np.zeros_like(A);one=np.ones_like(A)
        det=A*C-B*B;valid=det>1e-12*A*C;safe=np.where(valid,det,1.)
        s=(B*E-C*D)/safe;t=(A*E-B*D)/safe
        ok=valid&(s>=0)&(s<=1)&(t>=0)&(t<=1)
        ss=np.stack([zero,one,np.clip(-D/A,0,1),np.clip((B-D)/A,0,1),s])
        tt=np.stack([np.clip(E/C,0,1),np.clip((E+B)/C,0,1),zero,one,t])
        dif=delta[None,:,:]+ss[:,:,None]*u-tt[:,:,None]*w
        ds=np.sum(dif*dif,2);ds[-1,~ok]=np.inf
        idx=np.argmin(ds,axis=0);cols=np.arange(len(i));dist=np.sqrt(ds[idx,cols]);s=ss[idx,cols];t=tt[idx,cols]
        gap=dist-self.p.thickness;over=np.maximum(-gap,0);active=np.flatnonzero(over>0);Q=np.zeros(self.nd);force=0.;potential=0.
        if len(active):
            # Pair-count normalization is exploratory, not contact convergence proof.
            kn=self.self_kn*(12/self.p.n)**2;cn=self.self_cn*(12/self.p.n)**2
            J=self.node_jacobians(q);v=np.zeros(self.nd) if v is None else v
            for k in active:
                nrm=dif[idx[k],k]/dist[k] if dist[k]>1e-12 else np.array([-u[k,1],u[k,0]])/np.sqrt(A[k])
                dj=(1-s[k])*J[i[k]]+s[k]*J[i[k]+1]-(1-t[k])*J[j[k]]-t[k]*J[j[k]+1]
                N=max(0.,kn*over[k]-cn*(nrm@dj@v)) if with_force else kn*over[k]
                Q+=dj.T@(nrm*N);force+=N;potential+=.5*kn*over[k]**2
        k=int(np.argmin(gap))
        return dict(Q=Q,potential_J=potential,active_pairs=len(active),min_clearance_m=float(gap[k]),max_overlap_m=float(np.max(over)),normal_force_sum_N=force,closest_pair=[int(i[k]),int(j[k])])

def seed_from(q,n):
    old=len(q)-2
    return np.r_[q[:2],np.interp((np.arange(n)+.5)/n,(np.arange(old)+.5)/old,np.unwrap(q[2:]))]

def run(a):
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out=Path(a.out);fig=Path(a.figures);out.mkdir(parents=True,exist_ok=True);fig.mkdir(parents=True,exist_ok=True)
    base=MeshStrip(12);qbase,_=equilibrium_from_v16_geometry(base,a.geometry)
    records=[];shapes={};traces=[]
    for h in a.hardening:
        for n in a.segments:
            m=MeshStrip(n,h);q,diag=m.equilibrate(seed_from(qbase,n),maxiter=a.maxiter)
            audit=static_audit(m,q,diag);nodes=m.configuration(q)[0];shapes[(h,n)]=nodes
            record=dict(n=n,hardening12=h,hardening_actual=m.hardening,static=audit,optimizer=diag,dynamics=[])
            print('STATIC',n,h,'strain',audit['bending_strain_proxy'],'residual',audit['gradient_norm_scaled'],'overlap',audit['max_self_overlap_mm'],flush=True)
            if a.dynamic and n<=a.dynamic_max_n:
                dt=a.dt*(12/n)**2
                for case in a.cases:
                    for factor in a.dt_factors:
                        try:
                            result,rows=sim(m,q,case,dt*factor,a.duration);record['dynamics'].append(result);traces.extend([[n,h]+r for r in rows]);print('DYNAMIC',n,h,case,result['dt_s'],result['maximum_strain_proxy'],result['delta_com_z_mm'],flush=True)
                        except (RuntimeError,ValueError,ArithmeticError,np.linalg.LinAlgError) as e:
                            record['dynamics'].append(dict(case=case,dt_s=dt*factor,error=str(e)));print('FAILED',n,h,case,str(e),flush=True)
            records.append(record)
            (out/'v20_summary.json').write_text(json.dumps(dict(version='2.0',records=records,limitations=['Uncalibrated material and contact','Fixed arc exclusion may miss local folding','Pair-count normalization heuristic; not certified contact convergence','No obstacle or physical validation']),indent=2,default=json_safe)+'\n')
    with (out/'v20_static.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['n','hardening12','strain_proxy','gradient_norm_scaled','self_overlap_mm','shape_rms_vs_finest_mm'])
        for r in records:
            h,n=r['hardening12'],r['n']; ref=shapes[(h,max(a.segments))];p=shapes[(h,n)];s=np.linspace(0,1,201)
            interp=lambda z:np.column_stack([np.interp(s,np.linspace(0,1,len(z)),z[:,k]-z[0,k]) for k in range(2)])
            err=np.sqrt(np.mean(np.sum((interp(p)-interp(ref))**2,1)))*1000
            t=r['static'];w.writerow([n,h,t['bending_strain_proxy'],t['gradient_norm_scaled'],t['max_self_overlap_mm'],err])
    if traces:
        with (out/'v20_trace.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['n','hardening12','case','time_s','com_x_mm','com_z_mm','vcom_z_m_s','min_ground_gap_mm','ground_normal_N','max_ground_pen_mm','min_self_gap_mm','max_self_overlap_mm','active_self_pairs','max_strain_proxy','airborne','cumulative_ground_impulse_Ns','cumulative_self_impulse_Ns']);w.writerows(traces)
    f,ax=plt.subplots(1,2,figsize=(11,4))
    for (h,n),p in shapes.items():ax[0].plot(p[:,0]*1000,p[:,1]*1000,label=f'N={n}, h12={h:g}')
    for h in a.hardening:
        rr=[r for r in records if r['hardening12']==h];ax[1].plot([r['n'] for r in rr],[r['static']['bending_strain_proxy'] for r in rr],'o-',label=f'h12={h:g}')
    ax[0].set(xlabel='x [mm]',ylabel='z [mm]',title='Static equilibrium');ax[0].set_aspect('equal');ax[1].set(xlabel='Segments',ylabel='Strain proxy',title='Mesh and constitutive sensitivity');ax[1].axhline(.15,color='red',ls='--',label='Assumed screen')
    for x in ax:x.grid(alpha=.25);x.legend(fontsize=7)
    f.tight_layout();f.savefig(fig/'v20_convergence.png',dpi=150);plt.close(f)
    print('NOT A CERTIFIED JUMP OR TRAVERSAL')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--geometry',default='04_Obstacle_Traversal/results/v16_curled_takeoff/v16_equilibrium_nodes.csv');p.add_argument('--out',default='04_Obstacle_Traversal/results/v20_convergence');p.add_argument('--figures',default='04_Obstacle_Traversal/figures/v20_convergence');p.add_argument('--segments',nargs='+',type=int,default=[12,24,48]);p.add_argument('--hardening',nargs='+',type=float,default=[0.,1.]);p.add_argument('--maxiter',type=int,default=1300);p.add_argument('--dynamic',action='store_true');p.add_argument('--dynamic-max-n',type=int,default=24);p.add_argument('--dt',type=float,default=8e-6);p.add_argument('--dt-factors',nargs='+',type=float,default=[1.]);p.add_argument('--duration',type=float,default=.002);p.add_argument('--cases',nargs='+',default=['no_switch','rapid_switch','servo_rate']);a=p.parse_args();run(a)
