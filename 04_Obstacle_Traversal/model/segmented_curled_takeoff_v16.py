#!/usr/bin/env python3
"""ME696 v1.6: Curled-state safety audit and dynamic switch diagnostics.

Physics: same 12-link inextensible mass + bending/gravity, spatially patterned
magnetic moment, sampled penalty ground contact as v1.4/v1.5. NOT a calibrated
obstacle-crossing model. No self-contact *forces*; self-contact is audited.
Coordinates and internal units SI. Prior model versions remain unchanged.
"""
import argparse,csv,json,math
from dataclasses import replace
from pathlib import Path
import numpy as np
from segmented_magnetic_v13 import MagneticParameters
from magnetization_patterns_v15 import PatternedGroundedStrip,initial_seeds,equilibrium_metrics
from _segmented_dynamics_v12_reference import Parameters


def point_segment_distance(p,a,b):
    v=b-a
    t=np.clip(np.dot(p-a,v)/max(float(v@v),1e-30),0,1)
    return float(np.linalg.norm(p-(a+t*v)))

def orient(a,b,c):
    u=b-a;v=c-a
    return float(u[0]*v[1]-u[1]*v[0])

def intersect(a,b,c,d,eps=1e-13):
    o1,o2,o3,o4=orient(a,b,c),orient(a,b,d),orient(c,d,a),orient(c,d,b)
    return o1*o2 < -eps and o3*o4 < -eps

def self_contact_audit(nodes,thickness):
    """Nonadjacent segment capsule approximation; i,j separated by >1 links.
    The nearest pair i,i+2 can share a finite-thickness neighborhood at a
    sharp hinge; this conservative screen may reject valid high-curvature poses.
    """
    n=len(nodes)-1; dmin=math.inf; pair=None; intersects=[]
    for i in range(n):
        a,b=nodes[i],nodes[i+1]
        for j in range(i+2,n):
            c,d=nodes[j],nodes[j+1]
            if intersect(a,b,c,d):
                dd=0.;intersects.append((i,j))
            else:
                dd=min(point_segment_distance(a,c,d),point_segment_distance(b,c,d),
                       point_segment_distance(c,a,b),point_segment_distance(d,a,b))
            if dd<dmin: dmin=dd;pair=[i,j]
    return {'minimum_nonadjacent_centerline_gap_mm':float(dmin*1e3),
            'closest_pair':pair,'centerline_intersection_count':len(intersects),
            'finite_thickness_clearance_proxy_mm':float((dmin-thickness)*1e3),
            'finite_thickness_proxy_pass':bool(dmin >= thickness-1e-12 and not intersects),
            'note':'Conservative segment-capsule check, not exact soft-strip self-contact'}

def simulate_case(model,q0,case,dt,duration,log_every=5):
    s=np.r_[q0,np.zeros(model.nd)];n=int(round(duration/dt))
    samples=[];poses=[]; max_pen=0.;flight_start=None;flights=[];max_vup=-np.inf
    for k in range(n+1):
        t=k*dt;q,v=np.split(s,2)
        nodes,centers,jc,_=model.configuration(q,v)
        com=np.mean(centers,axis=0)
        vc=np.mean(np.einsum('kci,i->kc',jc,v),axis=0)
        contact_pts,_=model.contact_samples(q,v)
        gap=float(np.min(contact_pts[:,1]-model.p.radius))
        _,N,pen,_,_=model.acceleration_ground(q,v,model.commanded_angle(t,case),stiction=True)
        max_pen=max(max_pen,pen);max_vup=max(max_vup,float(vc[1]))
        airborne=(gap>5e-6 and N<1e-10)
        if airborne and flight_start is None:flight_start=t
        if not airborne and flight_start is not None:flights.append([flight_start,t]);flight_start=None
        if k%log_every==0 or k==n:
            samples.append([case,t,math.degrees(model.commanded_angle(t,case)),com[0]*1e3,com[1]*1e3,
                vc[0],vc[1],gap*1e3,N,pen*1e3,float(np.max(nodes[:,1]+model.p.radius)*1e3)])
        if k in (0,n//4,n//2,3*n//4,n):poses.append((case,t,nodes.copy()))
        if k<n:
            s=model.rk4_ground(s,t,dt,case,stiction=True)
            if not np.all(np.isfinite(s)) or np.max(np.abs(s[2:model.nd]))>1e5:
                raise RuntimeError(f'Numerical instability at {t:.9f}s ({case}); decrease dt')
    if flight_start is not None:flights.append([flight_start,duration])
    first=samples[0];last=samples[-1]
    return {'case':case,'duration_s':duration,'dt_s':dt,
            'com_delta_x_mm':last[3]-first[3],'com_delta_z_mm':last[4]-first[4],
            'max_com_z_mm':max(r[4] for r in samples),
            'max_com_upward_speed_m_s':max_vup,
            'max_ground_penetration_mm':max_pen*1e3,
            'flight_intervals_s':flights,
            'flight_detected':bool(flights),
            'obstacle_traversal':False},samples,poses

def run(out,figures,patterns,dt,duration,fast_switch_s,maxiter):
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out=Path(out);figures=Path(figures);out.mkdir(parents=True,exist_ok=True);figures.mkdir(parents=True,exist_ok=True)
    p=Parameters(kn=2000.,cn=.005,bending_damping=2e-11)
    mp=MagneticParameters(switch_duration_s=fast_switch_s)
    result={'version':'1.6','n_links':p.n,'step_height_mm':10*p.thickness*1e3,
            'patterns':{},'validated_traversal':False,'force_certified_takeoff':False,
            'model_limitation':'No inter-segment self-contact force, no calibrated magnetization, global stiction proxy and penalty ground contact',
            'actuator_note':'rapid_switch is hypothetical; measured servo rotates ~14.742 RPM, not a fast 162-degree switch'}
    rows=[];geometry=[];all_poses=[]
    fig,axes=plt.subplots(1,2,figsize=(11.4,4.4))
    for pattern in patterns:
        model=PatternedGroundedStrip(p,mp,pattern)
        seed=initial_seeds(model)['horizontal']
        q,diag=model.equilibrate(seed,model.commanded_angle(0,'no_switch'),maxiter=maxiter)
        nodes,_,_,_=model.configuration(q)
        audit=self_contact_audit(nodes,p.thickness)
        metrics=equilibrium_metrics(model,q,diag,'horizontal')
        metrics.update(audit)
        # Stability diagnostic: unperturbed time response and force residual.
        cases={}
        for case in ('no_switch','rapid_switch','servo_rate'):
            summary,trace,poses=simulate_case(model,q,case,dt,duration)
            cases[case]=summary;rows.extend([[pattern]+r for r in trace])
            all_poses.extend([(pattern,)+x for x in poses])
            axes[0].plot([r[1]*1e3 for r in trace],[r[4] for r in trace],label=f'{pattern} {case}')
            axes[1].plot([r[1]*1e3 for r in trace],[r[9] for r in trace],label=f'{pattern} {case}')
            print(pattern,case,'COM dz mm',round(summary['com_delta_z_mm'],6),
                  'flight',summary['flight_detected'],'pen mm',round(summary['max_ground_penetration_mm'],6),flush=True)
        metrics['no_switch_abs_com_z_drift_mm']=abs(cases['no_switch']['com_delta_z_mm'])
        metrics['no_switch_stability_screen_pass']=metrics['no_switch_abs_com_z_drift_mm'] < .01
        metrics['static_equilibrium_screen_pass']=(metrics['free_force_residual_scaled']<1e-5 and
            metrics['max_contact_penetration_mm']<.005 and metrics['friction_bound_pass'])
        # Force-generated takeoff is not certified merely by a flight window.
        result['patterns'][pattern]={'equilibrium':metrics,'cases':cases}
        for i,pt in enumerate(nodes): geometry.append([pattern,i,pt[0]*1e3,pt[1]*1e3])
        print('EQUILIBRIUM',pattern,'hinge',round(metrics['max_abs_hinge_deg'],2),
              'strain',round(metrics['strain_proxy'],3),'self_gap',round(audit['finite_thickness_clearance_proxy_mm'],4),
              'static_ok',metrics['static_equilibrium_screen_pass'],flush=True)
    axes[0].set(xlabel='Time [ms]',ylabel='COM z [mm]',title='12-link curved magnetization response')
    axes[1].set(xlabel='Time [ms]',ylabel='Maximum floor penetration [mm]',title='Penalty contact diagnostic')
    for ax in axes: ax.grid(alpha=.25);ax.legend(fontsize=6)
    fig.tight_layout();fig.savefig(figures/'v16_takeoff_diagnostics.png',dpi=170);plt.close(fig)
    fig,ax=plt.subplots(figsize=(7,4.5))
    for pattern in patterns:
        pts=np.array([[a,b] for pat,i,a,b in geometry if pat==pattern]);ax.plot(pts[:,0],pts[:,1],'.-',label=pattern)
    ax.axhline(0,color='k',lw=1);ax.set_aspect('equal',adjustable='datalim')
    ax.set(xlabel='x [mm]',ylabel='z [mm]',title='Computed equilibria: self-contact and strain require scrutiny')
    ax.grid(alpha=.25);ax.legend();fig.tight_layout();fig.savefig(figures/'v16_initial_shapes.png',dpi=170);plt.close(fig)
    with (out/'v16_dynamic_trace.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['pattern','case','time_s','field_deg','com_x_mm','com_z_mm','vcom_x_m_s',
                          'vcom_z_m_s','min_floor_gap_mm','normal_reaction_N','contact_penetration_mm','max_surface_mm']);w.writerows(rows)
    with (out/'v16_equilibrium_nodes.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['pattern','node_index','x_mm','z_mm']);w.writerows(geometry)
    (out/'v16_summary.json').write_text(json.dumps(result,indent=2,default=lambda o: bool(o) if isinstance(o,np.bool) else float(o))+'\n')
    return result

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',default='04_Obstacle_Traversal/results/v16_curled_takeoff')
    ap.add_argument('--figures',default='04_Obstacle_Traversal/figures/v16_curled_takeoff')
    ap.add_argument('--patterns',nargs='+',choices=['harmonic_45','harmonic_minus90','harmonic_0','alternating','uniform'],default=['harmonic_45','harmonic_minus90'])
    ap.add_argument('--duration',type=float,default=.0004)
    ap.add_argument('--dt',type=float,default=2e-6)
    ap.add_argument('--switch-s',type=float,default=.001)
    ap.add_argument('--maxiter',type=int,default=1600)
    a=ap.parse_args()
    data=run(a.out,a.figures,a.patterns,a.dt,a.duration,a.switch_s,a.maxiter)
    print('SUMMARY',json.dumps({k:{'self_gap_mm':round(v['equilibrium']['finite_thickness_clearance_proxy_mm'],5),
       'no_switch_stable':bool(v['equilibrium']['no_switch_stability_screen_pass']),
       'rapid_flight':v['cases']['rapid_switch']['flight_detected']} for k,v in data['patterns'].items()},indent=2))
    print('TRAVERSAL NOT CERTIFIED')
