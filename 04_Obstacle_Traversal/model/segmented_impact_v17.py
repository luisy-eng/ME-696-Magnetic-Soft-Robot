#!/usr/bin/env python3
"""v1.7 diagnostic: multi-sample ground impulse through an entire field switch.

Experimental numerical model; *not* a calibrated physical takeoff prediction.
Reuses v1.2--v1.6 equations. Finite thickness and segment self-contact are
AUDITED only (they do not apply self-contact forces). Global stiction is an
approximation, not a per-contact Coulomb complementarity solve.
"""
import argparse,csv,json,math
from dataclasses import replace
from pathlib import Path
import numpy as np
from _segmented_dynamics_v12_reference import Parameters
from segmented_magnetic_v13 import MagneticParameters
from magnetization_patterns_v15 import PatternedGroundedStrip,initial_seeds,equilibrium_metrics
from segmented_curled_takeoff_v16 import self_contact_audit


def json_safe(obj):
    if isinstance(obj,(np.bool_,bool)):return bool(obj)
    if isinstance(obj,(np.integer,)):return int(obj)
    if isinstance(obj,(np.floating,)):return float(obj)
    if isinstance(obj,np.ndarray):return obj.tolist()
    raise TypeError(f'Cannot JSON serialize {type(obj)}')


def contact_state(model,q,v):
    pts,J=model.contact_samples(q,v)
    vel=np.einsum('sci,i->sc',J,v)
    depth=np.maximum(model.p.radius-pts[:,1],0.)
    N=np.where(depth>0,np.maximum(model.p.kn*depth-model.p.cn*vel[:,1],0.),0.)
    Ft=-model.p.mu*N*np.tanh(vel[:,0]/model.p.slip_speed)
    return pts,vel,depth,N,Ft


def equilibrium_from_v16_geometry(model,source):
    import csv
    entries=[]
    with open(source,newline='') as f:
        for r in csv.DictReader(f):
            if r['pattern']==model.pattern:entries.append((int(r['node_index']),float(r['x_mm'])*1e-3,float(r['z_mm'])*1e-3))
    if len(entries)!=model.p.n+1:raise ValueError(f'v16 geometry lacks {model.pattern}; need {model.p.n+1} nodes')
    pts=np.asarray([[x,z] for _,x,z in sorted(entries)])
    q=np.r_[pts[0],np.arctan2(np.diff(pts[:,1]),np.diff(pts[:,0]))]
    e,g=model.energy_gradient(q,model.commanded_angle(0,'no_switch'))
    # CSV had mm precision to ~1e-9 m; slight residual expected.
    return q,float(np.linalg.norm(g[1:]*np.r_[.001,np.ones(model.p.n)]/1e-8))


def state_metrics(model,q,v):
    nodes,centers,jc,_=model.configuration(q,v)
    com=np.mean(centers,axis=0)
    vcom=np.mean(np.einsum('kci,i->kc',jc,v),axis=0)
    pts,vel,depth,N,Ft=contact_state(model,q,v)
    # Gap is minimum of ground-contact samples. No floor reaction alone is not flight.
    gap=float(np.min(pts[:,1])-model.p.radius)
    # Independent criterion: all points above floor with a 5um numerical margin
    airborne=bool(gap>5e-6 and float(np.sum(N))<1e-10)
    audit=self_contact_audit(nodes,model.p.thickness)
    maxstrain=float(model.p.radius*np.max(np.abs(np.diff(q[2:])))/model.p.link_length)
    return dict(com_x_mm=float(com[0]*1e3),com_z_mm=float(com[1]*1e3),
       com_vx_m_s=float(vcom[0]),com_vz_m_s=float(vcom[1]),
       min_ground_gap_mm=gap*1e3,total_ground_normal_N=float(np.sum(N)),
       max_ground_penetration_mm=float(np.max(depth)*1e3),
       active_ground_contacts=int(np.count_nonzero(N>0)),
       normal_forces_N=N,friction_forces_N=Ft,
       airborne=airborne,max_strain_proxy=maxstrain,
       centerline_intersections=int(audit['centerline_intersection_count']),
       self_clearance_proxy_mm=float(audit['finite_thickness_clearance_proxy_mm']),
       max_upper_surface_mm=float((np.max(nodes[:,1])+model.p.radius)*1e3))


def simulate(model,q0,case,dt,duration,keep_stride=5):
    steps=int(round(duration/dt));dt=duration/steps
    state=np.r_[q0,np.zeros(model.nd)]
    rows=[];contacts=[];poses=[]
    max_pen=0.;max_speed=-np.inf;max_strain=0.;min_self=math.inf;max_impulse=0.
    Jnormal=0.;Jfriction=0.;per_contact=np.zeros(2*model.p.n+1)
    flight_start=None;flight_intervals=[];peak_com=-np.inf;first_com=None
    max_intersections=0;last_m=None
    for k in range(steps+1):
        t=k*dt;q,v=np.split(state,2)
        m=state_metrics(model,q,v)
        if first_com is None:first_com=(m['com_x_mm'],m['com_z_mm'])
        peak_com=max(peak_com,m['com_z_mm']);max_pen=max(max_pen,m['max_ground_penetration_mm'])
        max_speed=max(max_speed,m['com_vz_m_s']);max_strain=max(max_strain,m['max_strain_proxy'])
        min_self=min(min_self,m['self_clearance_proxy_mm']);max_intersections=max(max_intersections,m['centerline_intersections'])
        if m['airborne'] and flight_start is None: flight_start=t
        if not m['airborne'] and flight_start is not None:
            flight_intervals.append([flight_start,t]);flight_start=None
        if k<steps:
            _,_,_,N,Ft=contact_state(model,q,v)
            per_contact+=N*dt;Jnormal+=float(np.sum(N))*dt;Jfriction+=float(np.sum(Ft))*dt
        if k%keep_stride==0 or k==steps:
            rows.append([case,t,math.degrees(model.commanded_angle(t,case)),m['com_x_mm'],m['com_z_mm'],
                 m['com_vx_m_s'],m['com_vz_m_s'],m['min_ground_gap_mm'],m['total_ground_normal_N'],
                 m['max_ground_penetration_mm'],m['active_ground_contacts'],m['airborne'],
                 m['max_strain_proxy'],m['self_clearance_proxy_mm'],m['centerline_intersections'],
                 m['max_upper_surface_mm'],Jnormal,Jfriction])
        if k%(max(1,steps//8))==0 or k==steps:
            poses.append((case,t,model.configuration(q)[0].copy()))
        if k<steps:
            state=model.rk4_ground(state,t,dt,case,stiction=True)
            if not np.all(np.isfinite(state)) or np.max(np.abs(state[2:model.nd]))>1e5:
                raise RuntimeError(f'unstable {case} step={k},t={t}; reduce dt')
        last_m=m
    if flight_start is not None:flight_intervals.append([flight_start,duration])
    summary={'duration_s':duration,'dt_s':dt,'case':case,
       'delta_com_x_mm':float(last_m['com_x_mm']-first_com[0]),
       'delta_com_z_mm':float(last_m['com_z_mm']-first_com[1]),
       'peak_com_z_mm':peak_com,'peak_com_up_speed_m_s':max_speed,
       'peak_penetration_mm':max_pen,'maximum_strain_proxy':max_strain,
       'minimum_self_clearance_proxy_mm':min_self,'max_centerline_intersections':max_intersections,
       'normal_impulse_N_s':Jnormal,'tangential_impulse_N_s':Jfriction,
       'flight_intervals_s':flight_intervals,'lift_off_detected':bool(flight_intervals),
       'maximum_individual_normal_impulse_N_s':float(np.max(per_contact)),
       'per_contact_normal_impulses_N_s':per_contact.tolist(),
       'complete_obstacle_traversal':False}
    return summary,rows,poses


def run(out,figures,patterns,dt,duration,switch_s,kn,maxiter,geometry=None,case_set=None):
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out=Path(out);figures=Path(figures);out.mkdir(parents=True,exist_ok=True);figures.mkdir(parents=True,exist_ok=True)
    if case_set is None:case_set=['no_switch','rapid_switch','servo_rate']
    p=Parameters(kn=kn,cn=.005,bending_damping=2e-11)
    mp=MagneticParameters(switch_duration_s=switch_s)
    result={'version':'1.7','n_links':p.n,'duration_s':duration,'timestep_s':dt,
      'switch_duration_s':switch_s,'contact_stiffness_N_m':kn,
      'patterns':{},'verified_jump':False,'verified_obstacle_traversal':False,
      'limitations':['Ground penalty and global stick approximation are not contact complementarity',
      'Contact impulse is time-integrated penalty force, not an instantaneous collision impulse',
      'Self-contact only audited, no self-contact reaction',
      'Material and magnetic programming are assumed, not calibrated',
      'No obstacle geometry; cannot certify traversal',
      'Large strain proxies may exceed small-strain beam model validity',
      'Servo actuation is an approximate field-rate proxy']}
    allrows=[];allposes=[]
    for pattern in patterns:
        model=PatternedGroundedStrip(p,mp,pattern)
        if geometry:
            q,res=equilibrium_from_v16_geometry(model,geometry)
            eq={'equilibrium_source':'v16 CSV node geometry','scaled_free_gradient_residual':res}
        else:
            q,diag=model.equilibrate(initial_seeds(model)['horizontal'],maxiter=maxiter)
            eq={'equilibrium_source':'newly optimized','scaled_free_gradient_residual':float(diag['equilibrium_gradient_norm_scaled'])}
        eq['initial_audit']=self_contact_audit(model.configuration(q)[0],p.thickness)
        result['patterns'][pattern]={'equilibrium':eq,'cases':{}}
        for case in case_set:
            summary,rows,poses=simulate(model,q,case,dt,duration)
            result['patterns'][pattern]['cases'][case]=summary
            allrows.extend([[pattern]+r for r in rows]);allposes.extend([(pattern,)+r for r in poses])
            print(pattern,case,'dz_mm',round(summary['delta_com_z_mm'],7),'flight',summary['lift_off_detected'],
               'penetration_mm',round(summary['peak_penetration_mm'],7),
               'Jnormal_Ns',round(summary['normal_impulse_N_s'],11),flush=True)
    with (out/'v17_trace.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['pattern','case','time_s','field_deg','com_x_mm','com_z_mm',
          'vcom_x_m_s','vcom_z_m_s','ground_gap_mm','normal_reaction_N','penetration_mm',
          'contact_count','airborne','strain_proxy','self_clearance_mm','centerline_intersections',
          'max_surface_mm','cumulative_normal_impulse_Ns','cumulative_friction_impulse_Ns']);w.writerows(allrows)
    with (out/'v17_poses.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['pattern','case','time_s','node_index','x_mm','z_mm'])
        for pat,case,t,nodes in allposes:
            for i,node in enumerate(nodes):w.writerow([pat,case,t,i,*list(node*1e3)])
    fig,axes=plt.subplots(2,2,figsize=(11.5,7.5))
    for pat in patterns:
        for case in case_set:
            data=[r for r in allrows if r[0]==pat and r[1]==case]
            x=np.asarray([r[2]*1e3 for r in data]); label=f'{pat} {case}'
            axes[0,0].plot(x,[r[5] for r in data],label=label)
            axes[0,1].plot(x,[r[9] for r in data],label=label)
            axes[1,0].plot(x,[r[10] for r in data],label=label)
            axes[1,1].plot(x,[r[17] for r in data],label=label)
    for ax,title,ylabel in zip(axes.flat,('COM height','Ground normal reaction','Ground penetration','Accumulated normal impulse'),
        ('COM z [mm]','Normal force [N]','Penetration [mm]','Impulse [N s]')):
        ax.set(title=title,xlabel='Time [ms]',ylabel=ylabel);ax.grid(alpha=.3)
    axes[0,0].legend(fontsize=7)
    fig.suptitle('v1.7 full magnetic switch — exploratory penalty contact')
    fig.tight_layout();fig.savefig(figures/'v17_impact_diagnostics.png',dpi=155);plt.close(fig)
    (out/'v17_summary.json').write_text(json.dumps(result,indent=2,default=json_safe)+'\n')
    return result


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',default='04_Obstacle_Traversal/results/v17_full_switch')
    ap.add_argument('--figures',default='04_Obstacle_Traversal/figures/v17_full_switch')
    ap.add_argument('--patterns',nargs='+',default=['harmonic_minus90'])
    ap.add_argument('--cases',nargs='+',default=['no_switch','rapid_switch'],choices=['no_switch','rapid_switch','servo_rate'])
    ap.add_argument('--dt',type=float,default=4e-6)
    ap.add_argument('--duration',type=float,default=.002)
    ap.add_argument('--switch-s',type=float,default=.001)
    ap.add_argument('--contact-kn',type=float,default=2000.)
    ap.add_argument('--maxiter',type=int,default=1600)
    ap.add_argument('--geometry',default='04_Obstacle_Traversal/results/v16_curled_takeoff/v16_equilibrium_nodes.csv',help='v16 equilibrium nodes CSV; set to empty string to recalculate equilibria')
    a=ap.parse_args()
    result=run(a.out,a.figures,a.patterns,a.dt,a.duration,a.switch_s,a.contact_kn,a.maxiter,a.geometry,a.cases)
    print('SUMMARY',json.dumps({pat:{c:{'flight':v['lift_off_detected'],'peak_pen_mm':round(v['peak_penetration_mm'],6)}
      for c,v in item['cases'].items()} for pat,item in result['patterns'].items()},indent=2))
    print('NO OBSTACLE INCLUDED: TRAVERSAL NOT CERTIFIED')
