#!/usr/bin/env python3
"""ME696 v1.0 - reduced-order force-resolved magnetoelastic/impact jump screen.

IMPORTANT: This is NOT a validated jump model for the actual prototype. It uses
assumed spatial magnetization, stiffness, damping, and contact constitutive laws.
No launch velocity, launch angle, or energy-conversion efficiency is prescribed.

Four generalized DOFs: COM x,z; rigid orientation phi; uniform-curvature total
turn alpha. Configuration-dependent 4x4 mass matrix includes shape/rigid
coupling and geometric inertial terms but the uniformly curved shape remains
a restricted single bending mode, NOT an exact flexible finite-element model.
Contact forces from penalty+damper applied at discretized body surface and
projected to generalized coordinates. Magnetic force/torque from actual spatial
dipole field gradients evaluated at the strip sample points. Backward validation
of mass/energy and 3D pole orientation is still needed.
"""
import argparse, csv, json, math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

G=9.80665; MU0=4*math.pi*1e-7
L=.0037; W=.0015; H=.000185; E=84500.; RHO=1800.; M=62000.
MASS=RHO*L*W*H; EI=E*W*H**3/12
STEP_X=0.; STEP_W=.00035; STEP_H=10*H; RADIUS=H/2
MAG_SIDE=.01905; BR=1.45; MAG_Z=-.04102
MAG_MOMENT=BR/MU0*MAG_SIDE**3
SAMPLE_U=np.linspace(-.5,.5,25)
DIPOLE_U=np.linspace(-.5+1/24/2,.5-1/24/2,24)

# Unit-consistent time window: launch transient in ms. Full 1.83s servo sweep
# would need a longer integration, and is instead rate-limited via a bounded
# short observation window; never label as an actual servo clearance prediction.
def arc_shape(alpha,u):
    # tangent angle varies uniformly in arc length; alpha is total turn rad
    if abs(alpha)<1e-7:
        return np.column_stack((L*u,np.zeros_like(u)))
    return np.column_stack((L*np.sin(alpha*u)/alpha,
                            L*(1-np.cos(alpha*u))/alpha))

def shape_and_jac(phi,alpha,u):
    p=arc_shape(alpha,u)
    # COM-centered curve: q[:2] are actual center-of-mass coordinates.
    p=p-np.mean(p,axis=0)
    h=1e-5
    d_alpha=(arc_shape(alpha+h,u)-arc_shape(alpha-h,u))/(2*h)
    d_alpha-=np.mean(d_alpha,axis=0)
    c,s=math.cos(phi),math.sin(phi)
    R=np.array([[c,-s],[s,c]])
    r=p@R.T
    # derivatives wrt phi,alpha
    jphi=np.column_stack((-r[:,1],r[:,0]))
    ja=d_alpha@R.T
    return r,jphi,ja

def field(points, moment_angle):
    # Dipole field in x,z plane, m points along moment_angle.
    # Gradients evaluated via differences of this field (not constant-B torque).
    rv=points-np.array([0.,MAG_Z]); r2=np.sum(rv*rv,axis=1)
    mr=np.array([math.cos(moment_angle),math.sin(moment_angle)])*MAG_MOMENT
    rd=np.sqrt(r2); mdotr=rv@mr
    return MU0/(4*math.pi)*(3*rv*mdotr[:,None]/(r2[:,None]**2.5)-mr/(r2[:,None]**1.5))

def angle_command(t,initial,delta,duration):
    # Rotate magnetic dipole continuously, not magical switch at t=0.
    f=min(max(t/duration,0.),1.)
    return initial+delta*f

def obstacle_penetration(p):
    # point vs obstacle rectangle expanded by circle radius, signed distance
    cx=np.clip(p[0],STEP_X,STEP_X+STEP_W)
    cz=np.clip(p[1],0.,STEP_H)
    d=p-np.array([cx,cz]); mag=float(np.linalg.norm(d))
    if mag>1e-14:
        return max(0.,RADIUS-mag),d/mag
    # If point inside, push to nearest accessible face
    gaps=[(p[0]-STEP_X,np.array([-1.,0.])),
          (STEP_X+STEP_W-p[0],np.array([1.,0.])),
          (STEP_H-p[1],np.array([0.,1.])),
          (p[1],np.array([0.,-1.]))]
    gap,normal=min(gaps,key=lambda x:x[0])
    return max(0.,RADIUS+gap),normal

def derivative(q,qd,t,case,par):
    pos,vel=q[:2],qd[:2]; phi,alpha=q[2:]; phid,alphad=qd[2:]
    r,jphi,ja=shape_and_jac(phi,alpha,SAMPLE_U)
    pts=r+pos; vpts=vel+phid*jphi+alphad*ja
    # Use contact penalty, positive normal only, rate-dependent Kelvin-Voigt.
    frc=np.zeros_like(pts)
    maxpen=0.; groundN=0.; obstN=0.; no_contact=True
    for i,(p,v) in enumerate(zip(pts,vpts)):
        depth=RADIUS-p[1]
        if depth>0:
            normal=np.array([0.,1.]); vn=float(v@normal)
            N=max(0.,par['kn']*depth-par['cn']*vn)
            Ft=-par['mu']*N*math.tanh(float(v[0])/par['vslip'])
            frc[i]+=N*normal+np.array([Ft,0.]);groundN+=N
            maxpen=max(maxpen,depth);no_contact=False
        dep,n=obstacle_penetration(p)
        if dep>0:
            vn=float(v@n);N=max(0.,par['kn']*dep-par['cn']*vn)
            tangent=np.array([-n[1],n[0]])
            Ft=-par['mu']*N*math.tanh(float(v@tangent)/par['vslip'])
            frc[i]+=N*n+Ft*tangent;obstN+=N
            maxpen=max(maxpen,dep);no_contact=False
    # each contact sample represents an equal fraction of mass, and contact
    # stiffness is scaled by sample count to avoid mesh-dependent net forces.
    frc/=len(SAMPLE_U)
    groundN/=len(SAMPLE_U);obstN/=len(SAMPLE_U)
    # Magnetization fixed in material coordinates: assumed profile, not measured.
    rd,jpd,jad=shape_and_jac(phi,alpha,DIPOLE_U)
    world=rd+pos
    psi=phi+alpha*DIPOLE_U+par['mag_phase']+par['mag_winding']*DIPOLE_U
    moment=M*(L*W*H)/len(DIPOLE_U)*np.column_stack((np.cos(psi),np.sin(psi)))
    B=field(world,angle_command(t,case['a0'],case['da'],case['switch_s']))
    eps=2e-6
    Fx=np.sum(moment*(field(world+np.array([eps,0.]),angle_command(t,case['a0'],case['da'],case['switch_s']))-
                field(world-np.array([eps,0.]),angle_command(t,case['a0'],case['da'],case['switch_s'])))/(2*eps),axis=1)
    Fz=np.sum(moment*(field(world+np.array([0.,eps]),angle_command(t,case['a0'],case['da'],case['switch_s']))-
                field(world-np.array([0.,eps]),angle_command(t,case['a0'],case['da'],case['switch_s'])))/(2*eps),axis=1)
    FM=np.column_stack((Fx,Fz))
    # torque on each segment due to magnetization orientation in x-z
    tau=moment[:,0]*B[:,1]-moment[:,1]*B[:,0]
    Ftot=frc.sum(axis=0)+FM.sum(axis=0)+np.array([0.,-MASS*G])
    # contact generalized moment + magnetic torque; field-gradient moments
    Qphi=np.sum(frc*jphi)+np.sum(FM*jpd)+tau.sum()
    Qa=np.sum(frc*ja)+np.sum(FM*jad)+float(np.sum(tau*DIPOLE_U))
    # elastic curvature kappa=alpha/L.
    Qelastic=-EI*(alpha-par['rest_alpha'])/L
    # Full consistent 4 x 4 generalized mass matrix and geometric inertia.
    # Node Jacobians J_i map (x,z,phi,alpha) velocities to material velocities.
    Js=np.zeros((len(SAMPLE_U),2,4))
    Js[:,0,0]=1.;Js[:,1,1]=1.
    Js[:,:,2]=jphi;Js[:,:,3]=ja
    gen_mass=MASS*np.einsum('nik,nil->kl',Js,Js)/len(SAMPLE_U)
    # Jdot*qd = -phi_dot^2*r + 2*phi_dot*alpha_dot*E*jalpha
    #           + alpha_dot^2*R*f_{alpha,alpha}.
    h2=2e-4
    aa_plus=arc_shape(alpha+h2,SAMPLE_U);aa_minus=arc_shape(alpha-h2,SAMPLE_U);aa0=arc_shape(alpha,SAMPLE_U)
    f_aa=(aa_plus-2*aa0+aa_minus)/(h2*h2)
    f_aa-=f_aa.mean(axis=0)
    cc,ss=math.cos(phi),math.sin(phi)
    Rmat=np.array([[cc,-ss],[ss,cc]])
    raa=f_aa@Rmat.T
    Ejalpha=np.column_stack((-ja[:,1],ja[:,0]))
    jdotqdot=-phid**2*r+2*phid*alphad*Ejalpha+alphad**2*raa
    centrifugal=MASS*np.einsum('nik,ni->k',Js,jdotqdot)/len(SAMPLE_U)
    Q=np.array([Ftot[0],Ftot[1],Qphi-par['dphi']*phid,
                Qa+Qelastic-par['dalpha']*alphad])
    acc=np.linalg.solve(gen_mass,Q-centrifugal)
    Im=float(gen_mass[2,2]);Ia=float(gen_mass[3,3])
    # energies for diagnostic only; full kinetic form uses gen_mass.
    Ue=.5*EI*(alpha-par['rest_alpha'])**2/L
    Umag=-float(np.sum(moment*B))
    return acc,dict(ground_N=groundN,obstacle_N=obstN,max_pen_m=maxpen,
         mag_tau_Nm=float(tau.sum()),mag_fx_N=float(FM[:,0].sum()),
         mag_fz_N=float(FM[:,1].sum()),alpha_rad=alpha,
         elastic_J=Ue,magnetic_J=Umag,airborne=bool(no_contact),
         Im_kgm2=Im,Ialpha_kgm2=Ia)

def geometry_metrics(q):
    r,_,_=shape_and_jac(q[2],q[3],SAMPLE_U)
    p=r+q[:2]
    clearance=float(np.min(p[:,0])-RADIUS-(STEP_X+STEP_W))
    dzmin=float(np.min(p[:,1])-RADIUS)
    # obstacle gap from sampled material points with circular radius
    min_step=float('inf')
    for v in p:
        dep,_=obstacle_penetration(v)
        # signed clearance to expanded step from v
        dx=max(STEP_X-v[0],0.,v[0]-STEP_X-STEP_W)
        dz=max(-v[1],0.,v[1]-STEP_H)
        val=math.hypot(dx,dz)-RADIUS if (dx>0 or dz>0) else -dep
        min_step=min(min_step,val)
    return clearance,dzmin,min_step,p

def run(case,par,dt,tfinal,save_every):
    alpha=par['alpha0'];phi=par['phi0']
    r,_,_=shape_and_jac(phi,alpha,SAMPLE_U)
    # Initial pose left of step, resting with tiny contact preload
    x=STEP_X-(max(r[:,0])+RADIUS+par['approach_gap'])
    z=RADIUS-min(r[:,1])-1e-6
    q=np.array([x,z,phi,alpha],dtype=float);qd=np.zeros(4)
    trace=[];poses=[];first_airborne=None;max_pen=0.;max_speed=0.;
    ground_impulse=0.;obstacle_impulse=0.;peak_ground_force=0.;peak_obstacle_force=0.;max_outer_strain=0.
    n=int(round(tfinal/dt))
    for i in range(n+1):
        time=i*dt
        acc,diag=derivative(q,qd,time,case,par)
        ground_impulse+=dt*diag['ground_N'];obstacle_impulse+=dt*diag['obstacle_N']
        peak_ground_force=max(peak_ground_force,diag['ground_N'])
        peak_obstacle_force=max(peak_obstacle_force,diag['obstacle_N'])
        max_outer_strain=max(max_outer_strain,H*abs(q[3])/(2*L))
        max_pen=max(max_pen,diag['max_pen_m'])
        if i%save_every==0 or i==n:
            rear,floor,step,points=geometry_metrics(q)
            vcom=float(np.linalg.norm(qd[:2]));max_speed=max(max_speed,vcom)
            row={'t_s':time,'x_mm':q[0]*1e3,'z_mm':q[1]*1e3,
              'vx_m_s':qd[0],'vz_m_s':qd[1],
              'phi_deg':math.degrees(q[2]),'alpha_deg':math.degrees(q[3]),
              'rear_clearance_mm':rear*1e3,'floor_gap_mm':floor*1e3,
              'step_gap_mm':step*1e3,'field_angle_deg':math.degrees(angle_command(time,case['a0'],case['da'],case['switch_s'])),
              **diag}
            trace.append(row);poses.append(points)
            # This is a detachment CANDIDATE, not a certified impact-driven jump.
            if first_airborne is None and diag['airborne'] and time>1e-5 and qd[1]>0:
                first_airborne={'t_s':time,'vx_m_s':qd[0],'vz_m_s':qd[1],
                    'angle_deg':math.degrees(math.atan2(qd[1],qd[0])), 'speed_m_s':vcom}
            max_pen=max(max_pen,diag['max_pen_m'])
        if i==n:break
        # Semi-implicit Euler for linear momenta and reduced bending rotation.
        # No speed/angle imposed. Viscoelastic damping removes energy.
        qd+=dt*acc
        q+=dt*qd
        # detect divergence rather than cap accelerations/velocities invisibly
        if not np.isfinite(q).all() or max(abs(q[2]),abs(q[3]))>40 or np.linalg.norm(qd[:2])>20 or np.max(np.abs(qd[2:]))>2e5:
            return trace,poses,dict(status='numerical_divergence',time_s=time,first_airborne_candidate=first_airborne)
    return trace,poses,dict(status='integrated',time_s=tfinal,first_airborne_candidate=first_airborne,
      max_recorded_contact_penetration_mm=max_pen*1e3,max_recorded_com_speed_m_s=max_speed,
      integrated_ground_normal_impulse_Ns=ground_impulse,
      integrated_obstacle_normal_impulse_Ns=obstacle_impulse,
      peak_ground_normal_force_N=peak_ground_force,
      peak_obstacle_normal_force_N=peak_obstacle_force,
      max_outer_fiber_bending_strain=max_outer_strain)

def summarize(trace,meta,case,par):
    tol=2e-5 # 20 micrometer max allowed penetration, illustrative (NOT material validation)
    crossing=[r for r in trace if r['rear_clearance_mm']>0 and r['floor_gap_mm']>=-tol*1e3 and r['step_gap_mm']>=-tol*1e3]
    maxpen=max([r['max_pen_m'] for r in trace],default=float('nan'))
    max_z=max([r['z_mm'] for r in trace],default=float('nan'))
    # Unacceptable penetration or numerical divergence invalidates demonstration.
    accepted=meta['status']=='integrated' and bool(crossing) and maxpen<=tol
    return {'case':case['name'],'input':case,'model':'four-DOF curvature+rigid-body force/contact reduction',
            'physics':{'magnetization_pattern':'ASSUMED','ground_contact':'penalty Kelvin-Voigt with smoothed Coulomb',
              'mass_matrix':'configuration-dependent 4x4 nodal mass with geometric inertial terms',
              'contact_sampled':True,'magnet_dipole_far_field':True},
            'material':{'L_m':L,'width_m':W,'thickness_m':H,'rho_kg_m3':RHO,'E_Pa':E,'M_A_m':M,
              'mass_kg':MASS,'EI_Nm2':EI,'obstacle_height_m':STEP_H,'ratio_h_t':STEP_H/H},
            'parameters':par,'execution':meta,'n_recorded_states':len(trace),
            'max_COM_z_mm':max_z,
            'max_penetration_mm':max(maxpen*1e3,meta.get('max_recorded_contact_penetration_mm',0.)),
            'first_geometric_full_crossing':next(({'t_s':x['t_s'],'rear_clearance_mm':x['rear_clearance_mm']} for x in crossing),None),
            'geometry_crossed_screen':bool(crossing),
            'resolved_model_crossing_within_penalty_tolerance':bool(accepted),
            'physical_prototype_jump_verified':False,
            'rubric_traversal_certified':False,
            'warning':'A numerical crossing, if any, applies ONLY to this assumed reduced-order model; not validated with real coil/servo actuation or measured magnetization.'}

def save_case(root,figroot,case,par,dt,tfinal,save_every):
    trace,poses,meta=run(case,par,dt,tfinal,save_every)
    summary=summarize(trace,meta,case,par)
    path=root/case['name'];figp=figroot/case['name'];path.mkdir(parents=True,exist_ok=True);figp.mkdir(parents=True,exist_ok=True)
    if trace:
        with (path/'trace.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(trace[0].keys()));w.writeheader();w.writerows(trace)
        arr=np.stack(poses)
        np.savez_compressed(path/'geometry.npz',points_x_m=arr[:,:,0],points_z_m=arr[:,:,1],t_s=np.array([x['t_s'] for x in trace]))
        fig,ax=plt.subplots(figsize=(10,5.5));
        ax.add_patch(Rectangle((STEP_X*1e3,0),STEP_W*1e3,STEP_H*1e3,fc='#d69c73',ec='#8a533d',alpha=.7))
        ids=np.unique(np.linspace(0,len(trace)-1,8,dtype=int))
        for j in ids:
            ax.plot(poses[j][:,0]*1e3,poses[j][:,1]*1e3,lw=1.8,label=f"{trace[j]['t_s']*1e3:.1f}ms")
        ax.axhline(0,color='black',lw=1);ax.set_aspect('equal',adjustable='box');ax.set(xlabel='X (mm)',ylabel='Z (mm)',title=case['name']+' | '+('CONDITIONAL PASS' if summary['resolved_model_crossing_within_penalty_tolerance'] else 'NO CERTIFIED TRAVERSAL'))
        ax.grid(alpha=.25);ax.legend(fontsize=8,ncol=2);fig.tight_layout();fig.savefig(figp/'poses.png',dpi=170);plt.close(fig)
        fig,axs=plt.subplots(2,1,figsize=(10,7),sharex=True)
        ts=np.array([x['t_s'] for x in trace])*1e3
        axs[0].plot(ts,[x['z_mm'] for x in trace],label='COM Z');axs[0].axhline(STEP_H*1e3,color='red',ls='--',label='Obstacle top');axs[0].set_ylabel('Z (mm)');axs[0].legend();axs[0].grid(alpha=.2)
        axs[1].plot(ts,[x['rear_clearance_mm'] for x in trace],label='Rear edge - far step');axs[1].axhline(0,color='red',ls='--');axs[1].set(xlabel='Time (ms)',ylabel='Clearance (mm)');axs[1].grid(alpha=.2);fig.tight_layout();fig.savefig(figp/'metrics.png',dpi=170);plt.close(fig)
    (path/'summary.json').write_text(json.dumps(summary,indent=2))
    return summary

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',type=Path,default=Path('04_Obstacle_Traversal/results/v10_dynamic'))
    ap.add_argument('--case',choices=['both','rapid','servo'],default='both')
    ap.add_argument('--figures',type=Path,default=Path('04_Obstacle_Traversal/figures/v10_dynamic'))
    ap.add_argument('--dt-us',type=float,default=10.)
    ap.add_argument('--duration-ms',type=float,default=30.)
    ap.add_argument('--record-every',type=int,default=30)
    ap.add_argument('--fast-ms',type=float,default=5.)
    ap.add_argument('--servo-rpm',type=float,default=14.742)
    ap.add_argument('--contact-kn',type=float,default=30.)
    ap.add_argument('--contact-cn',type=float,default=.015)
    ap.add_argument('--friction',type=float,default=.35)
    ap.add_argument('--mag-phase-deg',type=float,default=45.)
    ap.add_argument('--mag-winding-deg',type=float,default=-360.)
    ap.add_argument('--initial-curl-deg',type=float,default=250.)
    ap.add_argument('--rest-curl-deg',type=float,default=0.)
    ap.add_argument('--initial-phi-deg',type=float,default=0.)
    ap.add_argument('--initial-field-deg',type=float,default=-90.)
    ap.add_argument('--field-step-deg',type=float,default=162.)
    ap.add_argument('--approach-gap-mm',type=float,default=.2)
    args=ap.parse_args()
    par={'kn':args.contact_kn,'cn':args.contact_cn,'mu':args.friction,'vslip':.002,
         'mag_phase':math.radians(args.mag_phase_deg),'mag_winding':math.radians(args.mag_winding_deg),
         'alpha0':math.radians(args.initial_curl_deg),'rest_alpha':math.radians(args.rest_curl_deg),
         'phi0':math.radians(args.initial_phi_deg),
         'dphi':2e-9,'dalpha':2e-9,
         'approach_gap':args.approach_gap_mm*1e-3}
    cases=[{'name':'hypothetical_rapid_switch','a0':math.radians(args.initial_field_deg),
            'da':math.radians(args.field_step_deg),'switch_s':args.fast_ms*1e-3},
           {'name':'measured_servo_rate_short_window','a0':math.radians(args.initial_field_deg),
            'da':math.radians(args.field_step_deg),
            'switch_s':(args.field_step_deg/360.)*(60./args.servo_rpm)}]
    if args.case=='rapid':cases=cases[:1]
    if args.case=='servo':cases=cases[1:]
    args.out.mkdir(parents=True,exist_ok=True);args.figures.mkdir(parents=True,exist_ok=True)
    records=[]
    for c in cases:
        s=save_case(args.out,args.figures,c,par,args.dt_us*1e-6,args.duration_ms*1e-3,args.record_every)
        records.append(s)
        print(c['name'],s['execution']['status'],'airborne:',s['execution'].get('first_airborne_candidate'),
              'crossing:',s['resolved_model_crossing_within_penalty_tolerance'],
              'maxPen_mm:',s['max_penetration_mm'])
    overview={'version':'v1.0','methods':'field-gradient-driven four-DOF reduced-order dynamics + penalty impact',
       'full_mechanical_3D_finite_element_solution':False,'traversal_of_actual_hardware_verified':False,
       'cases':[{'name':x['case'],'crossed':x['geometry_crossed_screen'],
                 'accepted':x['resolved_model_crossing_within_penalty_tolerance'],
                 'launch':x['execution'].get('first_airborne_candidate'),
                 'max_z_mm':x['max_COM_z_mm'],
                 'max_contact_penetration_mm':x['max_penetration_mm']} for x in records]}
    (args.out/'v10_comparison.json').write_text(json.dumps(overview,indent=2))
    print(json.dumps(overview,indent=2))
if __name__=='__main__':main()
