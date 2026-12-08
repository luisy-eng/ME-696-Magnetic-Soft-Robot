#!/usr/bin/env python3
"""ME696 v1.1: equilibrated reduced-order magnetic jump diagnostic.

Numerical study, NOT experimental validation. Reuses v1.0 force/contact laws.
Determines initial z/phi/alpha by stationary potential minimization at fixed x,
checks the generalized-force residual, then simulates an unchanged-field control,
a hypothetical rapid 162-degree switch, and a measured servo-rate rotation.
No launch velocity, impact impulse, or success trajectory is prescribed.
"""
import argparse, csv, json, math
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import _v10_reference_v11 as m

# Units: meters, seconds, SI forces. Energy scale only aids optimizer conditioning.
ENERGY_SCALE=1e8

def potential(y,x,field_angle,par):
    z=float(y[0])*1e-3; phi=float(y[1]); alpha=float(y[2]);
    r,_,_=m.shape_and_jac(phi,alpha,m.SAMPLE_U)
    pts=r+np.array([x,z]); penetration=np.maximum(m.RADIUS-pts[:,1],0.)
    ground=.5*par['kn']*float(np.mean(penetration**2))
    # During the equilibrium solve, initial pose must not intersect the step.
    obstacle=0.
    for pt in pts:
        dep,_=m.obstacle_penetration(pt)
        obstacle+=.5*par['kn']*dep**2/len(pts)
    rd,_,_=m.shape_and_jac(phi,alpha,m.DIPOLE_U)
    psi=phi+alpha*m.DIPOLE_U+par['mag_phase']+par['mag_winding']*m.DIPOLE_U
    moments=m.M*m.L*m.W*m.H/len(m.DIPOLE_U)*np.column_stack((np.cos(psi),np.sin(psi)))
    magnetic=-float(np.sum(moments*m.field(rd+np.array([x,z]),field_angle)))
    elastic=.5*m.EI*(alpha-par['rest_alpha'])**2/m.L
    grav=m.MASS*m.G*z
    return ENERGY_SCALE*(ground+obstacle+magnetic+elastic+grav)

def equilibrium(par,field_angle,x,approach_gap,verbose=False):
    # We fix initial horizontal location during static relaxation; this is a
    # prescribed placement. Static horizontal friction feasibility is evaluated
    # afterwards, not silently assumed to hold.
    best=None
    bounds=[(-.15,4.0),(-2*math.pi,2*math.pi),(-2*math.pi,2*math.pi)]
    for phi0,alpha0 in [(0,par['alpha0']),(-2.3,5.5),(0,0),(1.,-2.),(-1.,3.)]:
        shape=m.shape_and_jac(phi0,alpha0,m.SAMPLE_U)[0]
        z0=max(.05,(m.RADIUS-min(shape[:,1]))*1e3)
        result=minimize(potential,[z0,phi0,alpha0],args=(x,field_angle,par),
             bounds=bounds,method='L-BFGS-B',jac='3-point',
             options={'maxiter':250,'ftol':1e-13,'gtol':2e-7})
        if best is None or result.fun<best.fun:best=result
    if not best.success:
        raise RuntimeError('Initial equilibrium optimizer did not converge: '+str(best.message))
    q=np.array([x,best.x[0]*1e-3,best.x[1],best.x[2]],dtype=float)
    # Move the entire configuration closer to step and recompute equilibrium.
    # The user-specified approach distance is a placement, not a magnetic prediction.
    for _ in range(4):
        shape=m.shape_and_jac(q[2],q[3],m.SAMPLE_U)[0]+q[:2]
        gap=m.STEP_X-np.max(shape[:,0])-m.RADIUS
        x_new=q[0]+(gap-approach_gap)
        if abs(x_new-x)<1e-6:break
        x=x_new
        res=minimize(potential,[q[1]*1e3,q[2],q[3]],args=(x,field_angle,par),
           bounds=bounds,method='L-BFGS-B',jac='3-point',
           options={'maxiter':300,'ftol':1e-13,'gtol':2e-7})
        if not res.success:raise RuntimeError('Placement relaxation failed: '+str(res.message))
        q=np.array([x,res.x[0]*1e-3,res.x[1],res.x[2]])
    shape=m.shape_and_jac(q[2],q[3],m.SAMPLE_U)[0]+q[:2]
    gap=m.STEP_X-np.max(shape[:,0])-m.RADIUS
    if gap<0:raise RuntimeError('Equilibrium placement overlaps obstacle')
    case={'name':'no_switch_control','a0':field_angle,'da':0.,'switch_s':.005}
    acceleration,di=m.derivative(q,np.zeros(4),0.,case,par)
    # Generalized dynamic accelerations z,phi,alpha should be near zero for
    # an initially balanced state; qdd_x need not be zero with smooth friction
    # at exactly vx=0 (static friction law absent).
    checks={'static_vertical_acc_m_s2':float(acceleration[1]),
            'static_angular_acc_phi_rad_s2':float(acceleration[2]),
            'static_angular_acc_alpha_rad_s2':float(acceleration[3]),
            'initial_horizontal_acc_m_s2':float(acceleration[0]),
            'initial_ground_normal_force_N':float(di['ground_N']),
            'initial_horizontal_magnetic_force_N':float(di['mag_fx_N']),
            'available_static_friction_bound_N':float(par['mu']*di['ground_N']),
            'horizontal_magnetic_force_within_friction_bound':bool(abs(di['mag_fx_N'])<=par['mu']*di['ground_N']),
            'initial_penetration_mm':float(di['max_pen_m']*1e3),
            'initial_step_clearance_mm':float(gap*1e3),
            'initial_bending_outer_fiber_strain':float(m.H*abs(q[3])/(2*m.L)),
            'initial_energy_scaled':float(best.fun),
            'fixed_x_initial_placement':True,
            'static_friction_equilibrium_solved':False}
    if verbose:print('EQUILIBRIUM',json.dumps(checks,indent=2))
    return q,checks

def simulate(q0,case,par,dt,duration,record_every):
    q=q0.copy();qd=np.zeros(4); rows=[];geom=[]
    n=int(round(duration/dt)); maxpen=0.;last_t=0.
    airborne_intervals=[];enter_air=None;takeoff_candidate=None
    ground_impulse=0.; obstacle_impulse=0.
    for k in range(n+1):
        t=k*dt;acc,di=m.derivative(q,qd,t,case,par)
        maxpen=max(maxpen,float(di['max_pen_m']))
        ground_impulse+=float(di['ground_N'])*dt
        obstacle_impulse+=float(di['obstacle_N'])*dt
        air=(di['ground_N']<1e-9 and di['obstacle_N']<1e-9)
        if air and enter_air is None:
            enter_air=t
            if qd[1]>0 and takeoff_candidate is None:
                takeoff_candidate={'time_s':float(t),'vx_m_s':float(qd[0]),'vz_m_s':float(qd[1]),
                    'speed_m_s':float(np.linalg.norm(qd[:2]))}
        if not air and enter_air is not None:
            airborne_intervals.append([float(enter_air),float(t)]);enter_air=None
        if k%record_every==0 or k==n:
            rear,floor,step,points=m.geometry_metrics(q)
            rows.append({'time_s':float(t),'field_angle_deg':math.degrees(m.angle_command(t,case['a0'],case['da'],case['switch_s'])),
                'com_x_mm':float(q[0]*1e3),'com_z_mm':float(q[1]*1e3),
                'vx_m_s':float(qd[0]),'vz_m_s':float(qd[1]),
                'phi_deg':math.degrees(q[2]),'alpha_deg':math.degrees(q[3]),
                'ground_N':float(di['ground_N']),'obstacle_N':float(di['obstacle_N']),
                'max_penetration_mm':float(di['max_pen_m']*1e3),
                'rear_past_far_edge_mm':float(rear*1e3),
                'floor_gap_mm':float(floor*1e3),'step_gap_mm':float(step*1e3),
                'geometry_fully_past_step':bool(rear>0 and floor>=-2e-5 and step>=-2e-5)})
            geom.append(points.copy())
        if k==n:break
        qd+=dt*acc; q+=dt*qd
        last_t=t
        if not np.isfinite(q).all() or max(abs(q[2]),abs(q[3]))>40 or np.linalg.norm(qd[:2])>20 or np.max(np.abs(qd[2:]))>2e5:
            return rows,geom,{'status':'numerical_divergence','t_s':float(t),'max_penetration_mm':maxpen*1e3}
    if enter_air is not None:airborne_intervals.append([float(enter_air),float(duration)])
    valid_flight=[p for p in airborne_intervals if p[1]-p[0]>=.0002]
    anycross=any(r['geometry_fully_past_step'] for r in rows)
    maxz=max(r['com_z_mm'] for r in rows)
    return rows,geom,{'status':'integrated','duration_s':float(duration),'max_penetration_mm':maxpen*1e3,
       'max_com_height_mm':maxz,'max_forward_com_mm':max(r['com_x_mm'] for r in rows),
       'flight_intervals_at_least_0p2ms':valid_flight,'takeoff_candidate':takeoff_candidate,
       'obstacle_crossed_sampled_geometry':anycross,
       'normal_ground_impulse_Ns':ground_impulse,'normal_obstacle_impulse_Ns':obstacle_impulse,
       'contact_force_verified_experimentally':False}

def save(out,fig,case,rows,geom,summary,q0):
    out.mkdir(parents=True,exist_ok=True);fig.mkdir(parents=True,exist_ok=True)
    with (out/'trace.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0].keys()));w.writeheader();w.writerows(rows)
    np.savez_compressed(out/'geometry.npz',time_s=np.array([r['time_s'] for r in rows]),
        node_x_m=np.array(geom)[:,:,0],node_z_m=np.array(geom)[:,:,1])
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    f,axs=plt.subplots(2,1,figsize=(10,7.2),sharex=True)
    T=np.array([r['time_s']*1e3 for r in rows]);
    axs[0].plot(T,[r['com_z_mm'] for r in rows],label='COM Z')
    axs[0].axhline(m.STEP_H*1e3,ls='--',c='black',label='1.85 mm step')
    axs[0].set_ylabel('COM height (mm)');axs[0].legend();axs[0].grid(alpha=.2)
    axs[1].plot(T,[r['rear_past_far_edge_mm'] for r in rows],label='Whole-strip far-edge clearance')
    axs[1].axhline(0,ls='--',c='black');axs[1].set(xlabel='Time (ms)',ylabel='Clearance (mm)');axs[1].grid(alpha=.2)
    f.suptitle(case['name']+' — force-driven, no prescribed launch velocity');f.tight_layout();f.savefig(fig/'metrics.png',dpi=155);plt.close(f)
    f,ax=plt.subplots(figsize=(10,5.5));ax.add_patch(Rectangle((0,0),m.STEP_W*1e3,m.STEP_H*1e3,fc='#b88162',alpha=.8))
    picks=np.unique(np.linspace(0,len(geom)-1,7,dtype=int))
    for j in picks:ax.plot(geom[j][:,0]*1e3,geom[j][:,1]*1e3,label=f'{rows[j]["time_s"]*1e3:.1f} ms')
    ax.axhline(0,c='black',lw=1);ax.set_aspect('equal',adjustable='box');ax.set(xlabel='X (mm)',ylabel='Z (mm)')
    ax.grid(alpha=.25);ax.legend(fontsize=8);ax.set_title(case['name']+' | '+('SAMPLED CROSS' if summary['obstacle_crossed_sampled_geometry'] else 'NO FULL CROSS'))
    f.tight_layout();f.savefig(fig/'poses.png',dpi=155);plt.close(f)

def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--out',type=Path,default=Path('04_Obstacle_Traversal/results/v11_equilibrated'))
    a.add_argument('--figures',type=Path,default=Path('04_Obstacle_Traversal/figures/v11_equilibrated'))
    a.add_argument('--duration-ms',type=float,default=20.)
    a.add_argument('--dt-us',type=float,default=5.)
    a.add_argument('--save-every',type=int,default=40)
    a.add_argument('--contact-kn',type=float,default=30.)
    a.add_argument('--contact-cn',type=float,default=.015)
    a.add_argument('--approach-gap-mm',type=float,default=.2)
    a.add_argument('--fast-ms',type=float,default=5.)
    a.add_argument('--servo-rpm',type=float,default=14.742)
    a.add_argument('--field-step-deg',type=float,default=162.)
    a.add_argument('--initial-field-deg',type=float,default=-90.)
    a.add_argument('--only',choices=['all','control','rapid','servo'],default='all')
    args=a.parse_args()
    par={'kn':args.contact_kn,'cn':args.contact_cn,'mu':.35,'vslip':.002,
         'mag_phase':math.radians(45),'mag_winding':math.radians(-360),
         'alpha0':math.radians(250),'rest_alpha':0.,'phi0':0.,
         'dphi':2e-9,'dalpha':2e-9,'approach_gap':args.approach_gap_mm*1e-3}
    a0=math.radians(args.initial_field_deg);delta=math.radians(args.field_step_deg)
    initial,eq=equilibrium(par,a0,-.0016,args.approach_gap_mm*1e-3,verbose=True)
    args.out.mkdir(parents=True,exist_ok=True);args.figures.mkdir(parents=True,exist_ok=True)
    (args.out/'initial_equilibrium.json').write_text(json.dumps({'q0_SI':initial.tolist(),'checks':eq,'parameters':par},indent=2))
    cases=[{'name':'no_switch_control','a0':a0,'da':0.,'switch_s':.005},
          {'name':'hypothetical_rapid_switch','a0':a0,'da':delta,'switch_s':args.fast_ms*1e-3},
          {'name':'measured_servo_rate','a0':a0,'da':delta,'switch_s':args.field_step_deg/360.*60./args.servo_rpm}]
    if args.only!='all':cases=[cases[{'control':0,'rapid':1,'servo':2}[args.only]]]
    summaries=[]
    for case in cases:
        rows,geom,s=simulate(initial,case,par,args.dt_us*1e-6,args.duration_ms*1e-3,args.save_every)
        s.update({'scenario':case,'model_version':'v1.1 equilibrium-prepared four-DOF force/contact reduced-order model',
          'assumed_magnetization':True,'prescribed_launch_velocity':False,
          'frictional_contact_transfer_certified':False,'physical_prototype_jump_verified':False,
          'successful_rubric_traversal_certified':False})
        if s['status']=='integrated':save(args.out/case['name'],args.figures/case['name'],case,rows,geom,s,initial)
        summaries.append(s)
        print('CASE',case['name'], 'status',s['status'],'max_z_mm',s.get('max_com_height_mm'),
              'flight_windows',s.get('flight_intervals_at_least_0p2ms'),'crossed',s.get('obstacle_crossed_sampled_geometry'),
              'penetration_mm',s.get('max_penetration_mm'))
    result={'model':'v1.1','initial_equilibrium':eq,'cases':summaries,
       'rubric_requirement':'complete simulated obstacle traversal h >=10t',
       'traversal_demonstrated':False,
       'explanation':'Full traversal is not claimed without a collision-tight, experimentally grounded magnetic/contact model.'}
    (args.out/'v11_comparison.json').write_text(json.dumps(result,indent=2))
    print('SAVED',args.out/'v11_comparison.json')

if __name__=='__main__':main()
