"""Step 4C — time-evolving 16-link overdamped flexible magnetic sheet.

A physically motivated, uncalibrated reduced-order model. Inextensible
segment geometry, Euler-Bernoulli joint energy, material-frame magnetization,
local distributed magnetic torques, gravity, and unilateral compliant contact
are evolved with a dissipative implicit step. Unlike Step 4B the shape is NOT
frozen. Prescribed input is a hypothetical magnetic-gradient time sequence;
NOT a prescribed body trajectory. No inertia, calibrated fluid dynamics,
self-contact, FEM, or physically realizable coil layout are claimed.
"""
from __future__ import annotations
from dataclasses import dataclass
import math
import numpy as np
from scipy.optimize import minimize
from .deformation import SheetParameters, magnetization_moments
from .coupled_rolling import CoupledSettings, relax_shape
from .obstacle_exploration import drive_envelope, gradient_tensor, sample_centerline

@dataclass(frozen=True)
class Settings:
    duration_s: float = 2.0
    lift_gradient_t_m: float = 4.5
    drive_gradient_t_m: float = 1.4
    bend_field_mt: float = 4.0
    obstacle_ratio: float = 10.
    obstacle_x0_mm: float = 3.10
    obstacle_width_mm: float = 1.35
    lift_pulse_s: float = .18
    drive_pulse_s: float = .85
    linear_drag_n_s_m: float = 1.3e-3
    angular_drag_n_m_s: float = 3.e-10
    density_kg_m3: float = 1500.
    contact_stiffness_n_m: float = 5.0
    contact_tangential_drag_n_s_m: float = 2.e-3
    frame_count: int = 121


def centerline(q:np.ndarray,ds:float)->tuple[np.ndarray,np.ndarray,np.ndarray]:
    """Centroid and absolute segment angles -> (nodes, mids, d(nodes)/d(theta))."""
    theta=q[2:];n=len(theta)
    u=np.column_stack((np.cos(theta),np.sin(theta)))
    p=np.vstack((np.zeros(2),np.cumsum(ds*u,axis=0)))
    nodes=p+q[:2]-p.mean(axis=0)
    mids=.5*(nodes[:-1]+nodes[1:])
    perp=np.column_stack((-u[:,1],u[:,0]))
    idx=np.arange(n+1)[:,None];j=np.arange(n)[None,:]
    factors=((idx>j).astype(float)-(n-j)/(n+1.))
    J=factors[:,:,None]*ds*perp[None,:,:]
    return nodes,mids,J


def contact_forces(nodes:np.ndarray,prev_nodes:np.ndarray, x0:float,x1:float,h:float,radius:float,
                   k:float, samples_per_link:int=4)->tuple[float,np.ndarray,int,int,int,float]:
    """Penalty-contact energy and force on nodes, sampling inside each link.

    Finite-radius sampled points enforce floor and rectangular obstacle,
    side chosen by prior position when approaching a vertical wall. Not exact
    continuous collision detection; small nonzero contact penetration remains.
    """
    n=len(nodes)-1
    fractions=np.arange(samples_per_link)/samples_per_link
    weights=fractions[None,:]
    a=nodes[:-1,None,:];b=nodes[1:,None,:]
    pts=(a*(1-weights[:,:,None])+b*weights[:,:,None]).reshape(-1,2)
    old=(prev_nodes[:-1,None,:]*(1-weights[:,:,None])+
         prev_nodes[1:,None,:]*weights[:,:,None]).reshape(-1,2)
    pts=np.vstack((pts,nodes[-1]));old=np.vstack((old,prev_nodes[-1]))
    forces=np.zeros_like(pts);energy=0.;wall_count=top_count=floor_count=0
    # contact force is the negative gradient of a quadratic local normal gap.
    floor_pen=np.maximum(0.,radius-pts[:,1]);
    forces[:,1]+=k*floor_pen
    energy+=.5*k*float(np.dot(floor_pen,floor_pen))
    floor_count=int((floor_pen>1e-12).sum())
    inside=(pts[:,0]>x0-radius)&(pts[:,0]<x1+radius)&(pts[:,1]<h+radius)
    max_pen=float(floor_pen.max())
    for i in np.flatnonzero(inside):
        xx,zz=pts[i]; ox,oz=old[i]
        left=xx-(x0-radius);right=(x1+radius)-xx;up=(h+radius)-zz
        # Keep original face when the node enters from a side; otherwise
        # choose nearest escape face for an interior point.
        if ox<=x0-radius+1e-12 and oz<h+radius: side=0
        elif ox>=x1+radius-1e-12 and oz<h+radius: side=1
        elif oz>=h+radius-1e-12: side=2
        else:side=int(np.argmin((left,right,up)))
        if side==0:pen=left;normal=np.array([-1.,0.]);wall_count+=1
        elif side==1:pen=right;normal=np.array([1.,0.]);wall_count+=1
        else:pen=up;normal=np.array([0.,1.]);top_count+=1
        forces[i]+=k*pen*normal
        energy+=.5*k*pen*pen
        max_pen=max(max_pen,float(pen))
    nodal=np.zeros_like(nodes)
    for seg in range(n):
        for j, f in enumerate(fractions):
            F=forces[seg*samples_per_link+j]
            nodal[seg]+=(1-f)*F
            nodal[seg+1]+=f*F
    nodal[-1]+=forces[-1]
    return energy,nodal,floor_count,wall_count,top_count,max_pen


def solve_flexible_study(p:SheetParameters,v:dict)->dict:
    s=Settings(duration_s=float(v['duration_s']),
               obstacle_ratio=float(v['obstacle_ratio']),
               lift_gradient_t_m=float(v.get('lift_gradient_t_m',4.5)),
               drive_gradient_t_m=float(v.get('drive_gradient_t_m',1.4)),
               bend_field_mt=float(v.get('bend_field_mt',4.0)),
               frame_count=int(v.get('flexible_frames',121)))
    if s.obstacle_ratio<10:raise ValueError('Obstacle height must be >= 10t')
    if not 61<=s.frame_count<=241:raise ValueError('flexible_frames must be between 61 and 241')
    if s.duration_s<=s.drive_pulse_s:raise ValueError('Study duration must exceed field-pulse duration')
    n=p.n_segments;ds=p.ds;radius=p.thickness_m*.5
    x0=s.obstacle_x0_mm*1e-3;x1=x0+s.obstacle_width_mm*1e-3;h=s.obstacle_ratio*p.thickness_m
    ini=relax_shape(p,CoupledSettings(magnet_distance_mm=float(v['distance_mm']),
                              magnet_turn_deg=0.,duration_s=s.duration_s,
                              n_steps=11,solver_maxiter=120),0.,0.)
    theta_init=np.unwrap(np.arctan2(np.diff(ini['nodes_m'][:,2]),np.diff(ini['nodes_m'][:,0])))
    q=np.r_[np.array([0.,0.]),theta_init]
    # Maintain the same shape as Step2F, set feet on floor, and place COM near x=0.
    nodes,_,_=centerline(q,ds)
    q[1]+=max(0.,radius-float(nodes[:,1].min()))
    init_com=q[:2].copy(); nodes,_,_=centerline(q,ds)
    N=n+1; node_masses=np.full(N,s.density_kg_m3*p.width_m*p.thickness_m*ds)
    node_masses[[0,-1]]*=.5
    weight=float(node_masses.sum()*9.81)
    kb=p.flexural_rigidity/ds
    beta=2*np.pi*(np.arange(n)+.5)/n+np.deg2rad(p.profile_phase_deg)
    mom0=p.magnetization_a_per_m*p.width_m*p.thickness_m*ds
    frames=[];timevals=np.linspace(0.,s.duration_s,s.frame_count)
    contact_stats=np.zeros(3,dtype=int); max_pen=0.;opt_fail=0
    above_corridor=False;crossing=False;cross_t=None;peak=0.
    prev_nodes=nodes.copy()

    def external_command(qold,t):
        th=qold[2:]
        mm=mom0*np.column_stack((np.cos(th+beta),np.sin(th+beta)))
        gx=s.drive_gradient_t_m*drive_envelope(t,s.drive_pulse_s)
        gz=s.lift_gradient_t_m*drive_envelope(t,s.lift_pulse_s)
        G=gradient_tensor(mm.sum(axis=0),gx,gz)
        # Drive force is the net field-gradient force at the *previous* pose;
        # coil feedback is assumed to update this command each frame.
        drive=G.T@mm.sum(axis=0)
        return G,gx,gz,drive

    def bend_field(t):
        # Hypothetical spatially uniform rotating field; zero gradient, hence
        # bending torque without any direct translational forcing.
        envelope=drive_envelope(t,.85,edge=.06)
        phase=2*np.pi*t/.85
        return s.bend_field_mt*1e-3*envelope*np.array([np.cos(phase),np.sin(phase)])

    def record(t,G,gx,gz):
        nonlocal peak,crossing,cross_t,above_corridor
        nodes,mids,_=centerline(q,ds)
        angles=q[2:]
        mag=mom0*np.column_stack((np.cos(angles+beta),np.sin(angles+beta)))
        eff=mag.sum(axis=0)
        qjoint=np.diff(angles)
        peak=max(peak,float(nodes[:,1].max()))
        samples=sample_centerline(nodes,divisions=8)
        in_corr=(samples[:,0]>x0-radius)&(samples[:,0]<x1+radius)
        if in_corr.any() and np.min(samples[in_corr,1])>=h+radius-1e-5: above_corridor=True
        if above_corridor and np.min(samples[:,0])>x1+radius-1e-5 and not crossing:
            crossing=True;cross_t=float(t)
        bb=(G@(mids-mids.mean(axis=0)).T).T + bend_field(t)
        smp=nodes[np.linspace(0,n,5).astype(int)]
        B=(G@(smp-q[:2]).T).T + bend_field(t)
        profile=[{'x':round(float(mids[i,0]*1e3),6),'z':round(float(mids[i,1]*1e3),6),
                  'mx':round(float(mag[i,0]/max(mom0,1e-30)),6),
                  'mz':round(float(mag[i,1]/max(mom0,1e-30)),6)} for i in range(n)]
        field=[{'x':round(float(pnt[0]*1e3),6),'y':0.,'z':round(float(pnt[1]*1e3),6),
                'bx':round(float(bo[0]*1e3),7),'bz':round(float(bo[1]*1e3),7),
                'bmag':round(float(np.linalg.norm(bo)*1e3),7)} for pnt,bo in zip(smp,B)]
        overlap=(samples[:,0]>x0-radius)&(samples[:,0]<x1+radius)
        ct='obstacle top' if np.any(overlap & (np.abs(samples[:,1]-(h+radius))<.00006)) else 'obstacle wall' if np.any(np.abs(samples[:,0]-(x0-radius))<.00006) else 'floor' if nodes[:,1].min()<radius+.00006 else 'free'
        return {'t_s':round(float(t),5),'magnet_deg':round(float(np.rad2deg(np.arctan2(eff[0],eff[1]))),3),
                'body_deg':round(float(np.rad2deg(np.mean(angles))),4),
                'x_mm':round(float((q[0]-init_com[0])*1e3),6),
                'z_mm':round(float(q[1]*1e3),6),
                'end_to_end_mm':round(float(np.linalg.norm(nodes[-1]-nodes[0])*1e3),6),
                'max_joint_deg':round(float(np.max(np.abs(np.rad2deg(qjoint)))),4),
                'torque_n_m':round(float(np.sum(mag[:,0]*bb[:,1]-mag[:,1]*bb[:,0])),12),
                'nodes_mm':np.round(nodes*1e3,6).tolist(),'profile':profile,'field':field,
                'lift_gradient_t_m':round(gz,5),'drive_gradient_t_m':round(gx,5),
                'bend_field_mt':round(float(np.linalg.norm(bend_field(t))*1e3),5),
                'force_x_uN':round(float((G@eff)[0]*1e6),5),
                'force_z_uN':round(float((G@eff)[1]*1e6),5),
                'contact':ct}

    G0,gx0,gz0,_=external_command(q,0.)
    frames.append(record(0.,G0,gx0,gz0))
    for it,t in enumerate(timevals[1:],1):
        dt=float(t-timevals[it-1]);oldq=q.copy();old_nodes=nodes.copy()
        G,gx,gz,drive=external_command(q,t-.5*dt)
        # Drift plus bending. No prescribed shape or translation.
        moment_scale=mom0
        def obj(jac_q):
            x=np.asarray(jac_q);angles=x[2:]
            nd,mid,J=centerline(x,ds)
            mag=moment_scale*np.column_stack((np.cos(angles+beta),np.sin(angles+beta)))
            BB=(G@(mid-x[:2]).T).T + bend_field(t-.5*dt)
            Bmid=BB
            # Bending energy and derivative (angles are continuous, no modulo).
            dd=np.diff(angles)
            bendU=.5*kb*np.dot(dd,dd)
            bendgrad=np.zeros(n)
            bendgrad[:-1]-=kb*dd
            bendgrad[1:]+=kb*dd
            # Distributed magnetic work and moment directions in the link frame.
            magnU=-float(np.sum(mag*Bmid))
            torq=mag[:,0]*Bmid[:,1]-mag[:,1]*Bmid[:,0]
            grad_theta=-torq
            # field acting on each segment center also exerts shape torques.
            fm=(G.T@mag.T).T
            fn=np.zeros_like(nd)
            fn[:-1]+=.5*fm;fn[1:]+=.5*fm
            grad_theta-=np.einsum('ijk,ik->j',J,fn)
            # Normal weight (distributed) + soft contact against step/floor.
            weightU=9.81*float(np.dot(node_masses,nd[:,1]))
            fn[:,1]-=node_masses*9.81
            contU,contfn,c_floor,c_wall,c_top,pen=contact_forces(nd,old_nodes,x0,x1,h,radius,s.contact_stiffness_n_m)
            fn+=contfn
            # Add only gravity/contact forces here (magnetic field forces accounted above).
            nonmag=fn-np.vstack((fm[0]*.5,(fm[:-1]+fm[1:])*.5,fm[-1]*.5))
            grad_theta-=np.einsum('ijk,ik->j',J,nonmag)
            # Work of virtual drive commanded at previous step (cannot be
            # represented by a simple global fixed N52 magnetic field).
            actU=-float(np.dot(drive,x[:2]-oldq[:2]))
            # Overdamped implicit update: viscous term over an integration frame.
            delta=x-oldq
            transU=.5*(s.linear_drag_n_s_m/dt)*float(np.dot(delta[:2],delta[:2]))
            angU=.5*(s.angular_drag_n_m_s/dt)*float(np.dot(delta[2:],delta[2:]))
            # Only tangential friction near occupied surfaces, modeled as drag.
            touch=(c_floor+c_top+c_wall)>0
            extra=s.contact_tangential_drag_n_s_m if touch else 0.
            fricU=.5*(extra/dt)*delta[0]**2
            gq=np.empty_like(x)
            gq[:2]=-drive+np.array([0.,weight])-np.sum(contfn,axis=0)
            gq[:2]+=(s.linear_drag_n_s_m/dt)*delta[:2]
            gq[0]+=(extra/dt)*delta[0]
            gq[2:]=bendgrad+grad_theta+(s.angular_drag_n_m_s/dt)*delta[2:]
            return (bendU+magnU+weightU+contU+actU+transU+angU+fricU)*1e9,gq*1e9
        # Restrict per-frame relative rotations only to keep the local optimizer
        # in the same continuous angle branch. NOT a physical joint limit.
        bounds=[((oldq[0]-.004)*1000,(oldq[0]+.004)*1000),
                (radius*1000,(oldq[1]+.004)*1000)] + [(a-.9,a+.9) for a in oldq[2:]]
        def scaled_obj(y):
            xy=y.copy();xy[:2]*=.001
            value,gradient=obj(xy)
            gradient[:2]*=.001
            return value,gradient
        starting=q.copy();starting[:2]*=1000
        result=minimize(scaled_obj,starting,jac=True,bounds=bounds,method='L-BFGS-B',
                        options={'maxiter':125,'gtol':1e-4,'ftol':1e-10,'maxls':25})
        if not result.success:opt_fail+=1
        q=result.x.copy();q[:2]*=.001
        nodes,_,_=centerline(q,ds)
        # Save penetration measurements, do not falsely claim strict
        # nonpenetration (penalty collisions permit small overlap).
        _,_,cf,cw,ct,pen=contact_forces(nodes,old_nodes,x0,x1,h,radius,s.contact_stiffness_n_m)
        contact_stats+=np.array([cf,cw,ct]);max_pen=max(max_pen,pen)
        frames.append(record(t,G,gx,gz))
        if not np.all(np.isfinite(q)):raise RuntimeError('Nonfinite flexible-sheet state')
    ee=np.array([f['end_to_end_mm'] for f in frames])
    geometry={'length_mm':round(p.length_m*1e3,5),'width_mm':round(p.width_m*1e3,5),
              'thickness_mm':round(p.thickness_m*1e3,5),'obstacle_height_mm':round(h*1e3,5),
              'obstacle_x0_mm':round(x0*1e3,5),'obstacle_x1_mm':round(x1*1e3,5),'cube_side_mm':19.05}
    maxB=max((b['bmag'] for f in frames for b in f['field']),default=0.)
    return {'study':'soft_obstacle',
            'model':'Step 4C — overdamped 16-link flexible sheet; bending elasticity and distributed virtual-gradient magnetic torque with compliant sampled contact',
            'mode':'SIMULATION ONLY — HYPOTHETICAL FIELD / UNCALIBRATED',
            'frames':frames,'geometry':geometry,
            'results':{'travel_mm':frames[-1]['x_mm'],'final_body_deg':frames[-1]['body_deg'],
                       'min_end_to_end_mm':round(float(ee.min()),6),'max_end_to_end_mm':round(float(ee.max()),6),
                       'shape_extension_change_mm':round(float(ee.max()-ee.min()),6),
                       'max_joint_angle_deg':round(max(f['max_joint_deg'] for f in frames),4),
                       'max_B_mT':maxB,'solve_s':0.,
                       'crossing':bool(crossing),'crossing_status':'Cleared the obstacle' if crossing else 'Did not clear the obstacle',
                       'clearance_time_s':round(cross_t,5) if cross_t is not None else None,
                       'peak_height_mm':round(peak*1e3,5),
                       'peak_floor_clearance_mm':round((peak-radius)*1e3,5),
                       'max_contact_penetration_mm':round(max_pen*1e3,6),
                       'contact_samples_floor':int(contact_stats[0]),'contact_samples_wall':int(contact_stats[1]),
                       'contact_samples_top':int(contact_stats[2]),'optimizer_not_converged_frames':opt_fail,
                       'wall_contacts':int(contact_stats[1]),'floor_or_top_contacts':int(contact_stats[0]+contact_stats[2]),
                       'weight_uN':round(weight*1e6,5),'landed':bool(nodes[:,1].min()<=radius+4e-5)},
            'limitations':[
              'Overdamped (no inertia): deformation evolves in time through a dissipative implicit joint/translation model, not full second-order flexible-body dynamics.',
              'Rigid inextensible segments with Euler-Bernoulli compliant joints; no self-contact, torsion, out-of-plane deformations, or measured material damping.',
              'Virtual feedback-oriented linear magnetic gradient and independently rotating uniform bending field are NOT produced by the supplied N52 permanent magnet or servos.',
              'Distributed magnetic moment uses a hypothesized one-cycle programming profile and illustrative material values.',
              'Contact uses finitely sampled quadratic penalty potentials and may allow nonzero penetration; it is not exact collision detection.',
              'Virtual drive, drag, friction and magnetization must be calibrated and independently verified; conditional simulation-only results are not experimental predictions.'
            ]}
