#!/usr/bin/env python3
"""ME696 v1.8: finite-thickness capsule penalty self-contact + strain validity gate.

Exploratory planar 12-link rigid-segment model. Contact gradient follows from
closest points on nonadjacent segment centerlines. Not a hyperelastic continuum,
not a certified self-contact complementarity solve, and NOT obstacle traversal.
All quantities SI. Previous model versions are imported, never modified.
"""
import argparse,csv,json,math
from dataclasses import replace
from pathlib import Path
import numpy as np
from scipy.linalg import solve
from segmented_impact_v17 import (json_safe, equilibrium_from_v16_geometry,contact_state)
from magnetization_patterns_v15 import PatternedGroundedStrip,initial_seeds
from _segmented_dynamics_v12_reference import Parameters
from segmented_magnetic_v13 import MagneticParameters


def closest_segments(a,b,c,d):
    """Closest points on two finite line segments in R2; returns s,t,pa,pb.
    Iterates one-dimensional boundary projections and possible interior stationary
    point (convex squared-distance quadratic). Handles degenerate parallel links.
    """
    u=b-a;v=d-c;w=a-c
    A=float(u@u);B=float(u@v);C=float(v@v);D=float(u@w);E=float(v@w)
    candidates=[]
    det=A*C-B*B
    if det>1e-12*A*C:
        s=(B*E-C*D)/det;t=(A*E-B*D)/det
        if 0<=s<=1 and 0<=t<=1:candidates.append((s,t))
    for s in (0.,1.):
        t=float(np.clip((E+B*s)/max(C,1e-30),0,1));candidates.append((s,t))
    for t in (0.,1.):
        s=float(np.clip((B*t-D)/max(A,1e-30),0,1));candidates.append((s,t))
    s,t=min(candidates,key=lambda st:float(np.sum((a+st[0]*u-c-st[1]*v)**2)))
    return s,t,a+s*u,c+t*v


class FiniteThicknessStrip(PatternedGroundedStrip):
    def __init__(self,p=None,mp=None,pattern='harmonic_minus90',self_kn=1500.,self_cn=.001):
        super().__init__(p,mp,pattern)
        self.self_kn=float(self_kn);self.self_cn=float(self_cn)
        if self.self_kn<0 or self.self_cn<0:raise ValueError('Contact parameters must be nonnegative')

    def self_contacts(self,q,v=None,with_force=True):
        """Capsule-force approximation for all nonadjacent links (j>=i+2).
        Simple sharp hinge can give a *false positive* for pairs (i,i+2),
        documented as an intentionally conservative thickness screen.
        """
        nodes,_,_,_=self.configuration(q)
        J=self.node_jacobians(q)
        if v is None:v=np.zeros(self.nd)
        totalQ=np.zeros(self.nd);potential=0.;contacts=0;min_clear=math.inf
        max_overlap=0.;normal_sum=0.;pair=None
        for i in range(self.p.n):
            for j in range(i+2,self.p.n):
                s,t,pa,pb=closest_segments(nodes[i],nodes[i+1],nodes[j],nodes[j+1])
                diff=pa-pb;dist=float(np.linalg.norm(diff));gap=dist-self.p.thickness
                if gap<min_clear:min_clear=gap;pair=[i,j]
                overlap=max(-gap,0.)
                if overlap==0:continue
                contacts+=1;max_overlap=max(max_overlap,overlap)
                potential+=.5*self.self_kn*overlap**2
                Ja=(1-s)*J[i]+s*J[i+1];Jb=(1-t)*J[j]+t*J[j+1]
                # At coincident closest points, a normal is nonunique: the
                # regularized branch is a model limitation rather than proof.
                if dist<1e-12:
                    edge=nodes[i+1]-nodes[i];normal=np.array([-edge[1],edge[0]])/max(np.linalg.norm(edge),1e-30)
                else:normal=diff/dist
                dJ=Ja-Jb
                relative_speed=float(normal@(dJ@v))
                N=max(0.,self.self_kn*overlap-self.self_cn*relative_speed) if with_force else self.self_kn*overlap
                totalQ+=dJ.T@(normal*N)
                normal_sum+=N
        return {'Q':totalQ,'potential_J':potential,'active_pairs':contacts,
                'min_clearance_m':float(min_clear),'max_overlap_m':max_overlap,
                'normal_force_sum_N':normal_sum,'closest_pair':pair}

    def energy_gradient(self,q,field):
        E,g=super().energy_gradient(q,field)
        sc=self.self_contacts(q,with_force=False)
        return E+sc['potential_J'],g-sc['Q']

    def acceleration_ground(self,q,v,field,stiction=True):
        p=self.p
        _,_,jc,jdotv=self.configuration(q,v)
        M=self.mass_matrix(q)
        f=-p.link_mass*np.einsum('kci,kc->i',jc,jdotv)
        f-=self.bending_gradient(q)
        f-=p.link_mass*p.gravity*np.sum(jc[:,1,:],axis=0)
        _,Qm,_=self.magnetic_energy_force(q,field);f+=Qm
        if p.bending_damping:
            dd=np.diff(v[2:]);f[2:-1]+=p.bending_damping*dd;f[3:]-=p.bending_damping*dd
        Qc,N,pen=self.ground_force(q,v);f+=Qc
        f+=self.self_contacts(q,v)['Q']
        # Preserve v1.7's global-stiction approximation for an A/B comparison.
        if stiction and N>0 and abs(v[0])<1e-7:
            af=solve(M[1:,1:],f[1:],assume_a='pos',check_finite=False)
            rx=float(M[0,1:]@af-f[0])
            if abs(rx)<=p.mu*N:return np.r_[0.,af],N,pen,rx,True
        return solve(M,f,assume_a='pos',check_finite=False),N,pen,0.,False


def sim(model,q0,case,dt,duration,strain_limit=.15):
    steps=int(round(duration/dt));dt=duration/steps
    state=np.r_[q0,np.zeros(model.nd)]
    rows=[];flight_start=None;flights=[];peak_pen=0;peak_self=0
    min_self=math.inf;max_strain=0.;max_up=-math.inf;J_ground=0;J_self=0
    initial_com=None;last_com=None;min_ground_gap=math.inf
    for k in range(steps+1):
        t=k*dt;q,v=np.split(state,2)
        nodes,centers,jc,_=model.configuration(q,v)
        com=np.mean(centers,axis=0);vcom=np.mean(np.einsum('kci,i->kc',jc,v),axis=0)
        if initial_com is None:initial_com=com.copy()
        last_com=com
        _,_,depth,N,_=contact_state(model,q,v)
        pts,_=model.contact_samples(q,v)
        gap=float(np.min(pts[:,1]-model.p.radius))
        sc=model.self_contacts(q,v)
        strain=float(model.p.radius*np.max(np.abs(np.diff(q[2:])))/model.p.link_length)
        airborne=bool(gap>5e-6 and np.sum(N)<1e-10)
        if airborne and flight_start is None:flight_start=t
        if not airborne and flight_start is not None:flights.append([flight_start,t]);flight_start=None
        min_self=min(min_self,sc['min_clearance_m']);peak_self=max(peak_self,sc['max_overlap_m'])
        max_strain=max(max_strain,strain);peak_pen=max(peak_pen,float(np.max(depth)))
        max_up=max(max_up,float(vcom[1]));min_ground_gap=min(min_ground_gap,gap)
        if k<steps:
            J_ground+=float(np.sum(N))*dt;J_self+=sc['normal_force_sum_N']*dt
        if k%max(1,steps//180)==0 or k==steps:
            rows.append([case,t,com[0]*1e3,com[1]*1e3,vcom[1],gap*1e3,
                float(np.sum(N)),float(np.max(depth))*1e3,sc['min_clearance_m']*1e3,
                sc['max_overlap_m']*1e3,sc['active_pairs'],strain,airborne,J_ground,J_self])
        if k<steps:
            state=model.rk4_ground(state,t,dt,case,stiction=True)
            if not np.all(np.isfinite(state)) or np.max(abs(state[2:model.nd]))>1e4:
                raise RuntimeError(f'Numerical instability at {t:.7f}s in {case}; reduce dt')
    if flight_start is not None:flights.append([flight_start,duration])
    return {'case':case,'duration_s':duration,'dt_s':dt,
      'delta_com_x_mm':float((last_com[0]-initial_com[0])*1e3),
      'delta_com_z_mm':float((last_com[1]-initial_com[1])*1e3),
      'maximum_upward_com_speed_m_s':max_up,'maximum_strain_proxy':max_strain,
      'strain_limit_screen':strain_limit,'strain_screen_pass':bool(max_strain<=strain_limit),
      'minimum_self_clearance_mm':min_self*1e3,'maximum_self_overlap_mm':peak_self*1e3,
      'self_contact_screen_pass':bool(min_self>=-1e-6),
      'maximum_floor_penetration_mm':peak_pen*1e3,
      'ground_normal_impulse_Ns':J_ground,'self_normal_impulse_Ns':J_self,
      'flight_intervals_s':flights,'numerical_liftoff':bool(flights),
      'physically_validated_jump':False,'obstacle_traversal':False},rows


def run(out,figures,geometry,patterns,dt,duration,self_kn,self_cn,strain_limit,skip_switch=False):
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out=Path(out);figures=Path(figures);out.mkdir(parents=True,exist_ok=True);figures.mkdir(parents=True,exist_ok=True)
    p=Parameters(kn=2000.,cn=.005,bending_damping=2e-11)
    mp=MagneticParameters(switch_duration_s=.001)
    results={'version':'1.8','self_contact_model':'nonadjacent centerline capsule penalty, nearest-pair contact normal',
      'kn_self_N_per_m':self_kn,'cn_self_Ns_per_m':self_cn,'strain_validity_screen':strain_limit,
      'patterns':{},'physically_certified_jump':False,'obstacle_traversal':False,
      'limitations':['Rigid links with linear EI hinges are NOT a large-strain hyperelastic material law',
       'Self-contact uses regularized penalty, with ambiguous normals at coincident centerlines',
       'Pair i,i+2 capsule approximation may over-reject adjacent high-curvature geometry',
       'Starting configurations are v1.6 equilibria without self-contact, NOT re-equilibrated self-contact configurations',
       'Initial self-contact can induce spurious relaxation even in no-switch control',
       'Global horizontal stiction approximation; finite contact complementarity not enforced',
       'Magnetic programming/material parameters not measured',
       'Fast switch hypothetical and not reproduced by current servo',
       'No obstacle geometry, no traversal claim']}
    allrows=[]
    for pattern in patterns:
        model=FiniteThicknessStrip(p,mp,pattern,self_kn,self_cn)
        if geometry:
            q0,_=equilibrium_from_v16_geometry(model,geometry)
        else:
            q0,_=model.equilibrate(initial_seeds(model)['horizontal'],maxiter=1200)
        sc=model.self_contacts(q0)
        results['patterns'][pattern]={'initial_self_clearance_mm':sc['min_clearance_m']*1e3,
          'initial_self_overlap_mm':sc['max_overlap_m']*1e3,'cases':{}}
        for case in (['no_switch'] if skip_switch else ['no_switch','rapid_switch']):
            summary,rows=sim(model,q0,case,dt,duration,strain_limit)
            results['patterns'][pattern]['cases'][case]=summary
            allrows.extend([[pattern]+r for r in rows])
            print(pattern,case,'flight',summary['numerical_liftoff'],
                  'strain',round(summary['maximum_strain_proxy'],4),
                  'self_overlap_mm',round(summary['maximum_self_overlap_mm'],5),
                  'dz_mm',round(summary['delta_com_z_mm'],5),flush=True)
    with (out/'v18_trace.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['pattern','case','time_s','com_x_mm','com_z_mm','vcom_z_m_s',
          'min_ground_gap_mm','ground_normal_N','max_ground_pen_mm','min_self_gap_mm',
          'max_self_overlap_mm','active_self_pairs','max_strain_proxy','airborne',
          'cumulative_ground_impulse_Ns','cumulative_self_impulse_Ns']);w.writerows(allrows)
    fig,axes=plt.subplots(2,2,figsize=(11,7))
    for pat in patterns:
        for case in results['patterns'][pat]['cases']:
            rr=[r for r in allrows if r[0]==pat and r[1]==case]
            x=np.array([r[2]*1e3 for r in rr]);label=f'{pat} {case}'
            for ax,index in zip(axes.flat,(4,9,10,13)):
                ax.plot(x,[r[index] for r in rr],label=label)
    for ax,title,ylabel in zip(axes.flat,('COM height','Self-contact clearance','Self-contact overlap','Outer-fiber bending strain proxy'),
       ('COM z [mm]','Clearance [mm]','Overlap [mm]','Strain proxy')):
        ax.set(title=title,xlabel='Time [ms]',ylabel=ylabel);ax.grid(alpha=.3)
    axes[1,1].axhline(strain_limit,color='red',ls='--',lw=1,label='chosen screening limit')
    axes[0,0].legend(fontsize=7);fig.suptitle('v1.8 capsule self-contact: exploratory only')
    fig.tight_layout();fig.savefig(figures/'v18_selfcontact_diagnostics.png',dpi=150);plt.close(fig)
    (out/'v18_summary.json').write_text(json.dumps(results,indent=2,default=json_safe)+'\n')
    return results

if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--out',default='04_Obstacle_Traversal/results/v18_selfcontact')
    a.add_argument('--figures',default='04_Obstacle_Traversal/figures/v18_selfcontact')
    a.add_argument('--geometry',default='04_Obstacle_Traversal/results/v16_curled_takeoff/v16_equilibrium_nodes.csv')
    a.add_argument('--patterns',nargs='+',default=['harmonic_minus90'])
    a.add_argument('--duration',type=float,default=.002)
    a.add_argument('--dt',type=float,default=4e-6)
    a.add_argument('--self-kn',type=float,default=1500.)
    a.add_argument('--self-cn',type=float,default=.001)
    a.add_argument('--strain-limit',type=float,default=.15,help='Assumed screening limit, NOT measured fracture strain')
    a.add_argument('--no-switch-only',action='store_true')
    x=a.parse_args()
    r=run(x.out,x.figures,x.geometry,x.patterns,x.dt,x.duration,x.self_kn,x.self_cn,x.strain_limit,x.no_switch_only)
    print('SUMMARY',json.dumps({k:{c:{'flight':v['numerical_liftoff'],'strain':round(v['maximum_strain_proxy'],3),
      'self_overlap_mm':round(v['maximum_self_overlap_mm'],4)} for c,v in p['cases'].items()}
      for k,p in r['patterns'].items()},indent=2))
    print('NO CERTIFIED JUMP OR OBSTACLE TRAVERSAL')
