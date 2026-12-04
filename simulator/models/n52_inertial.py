"""ME696 Step 4D: uncalibrated hardware-constrained inertial magnetic sheet.

The magnet is the supplied nominal 19.05-mm N52 cube rotated about y at the
specified servo angular rate. Its external field and gradient are evaluated
by finite-surface-charge quadrature on two magnetized cube faces, NOT by a
freely programmable coil-gradient input. Sheet dynamics: planar inextensible
link chain with actual mass matrix, Euler-Bernoulli joint bending, material-
frame magnetic moments, gravity, dissipative drag, compliant node contacts,
and a linearly implicit velocity step.

CAVEATS: no calibrated E/M/density/friction, cube Br assumed; no self-contact,
rolling friction law, 3D sheet flexure, or experimental verification. Outcomes
are *conditional predictions*, not proof of real jumping.
"""
from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from simulator.models.literature_reference import (
    HU_2018_LENGTH_M, HU_2018_WIDTH_M, HU_2018_THICKNESS_M,
    HU_2018_SOURCE, parameter_provenance,
)

MU0=4*np.pi*1e-7
CUBE_SIDE_M=0.01905
N52_BR_T=1.43  # lower nominal N52 remanence, not measured sample value


@dataclass(frozen=True)
class Parameters:
    n:int=16
    length_m:float=HU_2018_LENGTH_M
    width_m:float=HU_2018_WIDTH_M
    thickness_m:float=HU_2018_THICKNESS_M
    E_pa:float=100_000.
    Ms_a_m:float=60_000.
    phase_deg:float=0.
    density_kg_m3:float=1500.
    magnet_distance_m:float=.060
    magnet_x_m:float=0.
    magnet_z_m:float|None=None       # signed magnet center z relative to floor; default remains below
    obstacle_enabled:bool=True
    total_turn_deg:float=360.
    duration_s:float=2.
    obstacle_ratio:float=10.
    br_t:float=N52_BR_T
    contact_kn:float=2.0             # N/m per node
    contact_cn:float=.00030          # N*s/m per node
    contact_mu:float=.35             # smoothed sliding friction
    drag_linear:float=1.8e-6         # N*s/m per segment
    drag_rot:float=2.e-10            # N*m*s per segment angular DOF
    dt:float=.001
    frames:int=101
    magnet_initial_deg:float=0.
    preload_s:float=.08
    obstacle_x0_m:float=.0031
    obstacle_width_m:float=.00135

    @property
    def ds(self):return self.length_m/self.n
    @property
    def mass(self):return self.density_kg_m3*self.length_m*self.width_m*self.thickness_m
    @property
    def segment_mass(self):return self.mass/self.n
    @property
    def kb(self):return self.E_pa*self.width_m*self.thickness_m**3/(12*self.ds)
    @property
    def segment_moment(self):return self.Ms_a_m*self.width_m*self.thickness_m*self.ds
    @property
    def obstacle_h(self):return self.thickness_m*self.obstacle_ratio


def cube_charges(side=CUBE_SIDE_M, br=N52_BR_T, grid=4):
    """Magnetic surface-charge quadrature: face +/-z, 4x4 panels each."""
    if not 2<=grid<=12:raise ValueError('grid invalid')
    s=(np.arange(grid)+.5)*side/grid-side/2
    xx,yy=np.meshgrid(s,s,indexing='ij')
    lateral=np.column_stack((xx.ravel(),yy.ravel()))
    positions=[];charges=[]
    for sign in (-1,1):
        positions.append(np.column_stack((lateral,np.full(len(lateral),sign*side/2))))
        charges.append(np.full(len(lateral),sign*(br/MU0)*(side/grid)**2))
    return np.vstack(positions),np.concatenate(charges)

CHARGE_POINTS,CHARGE_VALUES=cube_charges()


def cube_field_gradient(points_xyz,center_xyz,angle_deg,br_t=N52_BR_T):
    """Return outside-magnet B (T), grad B[j,k]=d B_j / d x_k (T/m).

    The cube is uniformly magnetized along its LOCAL z axis, and rigidly
    rotates around GLOBAL y. The 32 magnetic surface-charge quadrature
    samples approximate the finite cube. Outside the magnet only.
    """
    pos=np.asarray(points_xyz,dtype=float)
    if pos.ndim==1:pos=pos[None,:]
    if pos.shape[-1]!=3:raise ValueError('points need three coordinates')
    a=np.deg2rad(angle_deg);co,si=np.cos(a),np.sin(a)
    R=np.array([[co,0,si],[0,1,0],[-si,0,co]])
    source=CHARGE_POINTS@R.T+np.asarray(center_xyz)[None,:]
    sep=pos[:,None,:]-source[None,:,:]
    r2=np.einsum('ijk,ijk->ij',sep,sep)
    if np.min(r2)<(CUBE_SIDE_M*.05)**2:raise ValueError('sampling point too near cube surface')
    inv3=r2**(-1.5);inv5=inv3/r2
    c=1e-7*br_t/N52_BR_T*CHARGE_VALUES[None,:]
    B=np.einsum('ij,ijk->ik',c*inv3,sep)
    ident=np.eye(3)
    G=np.einsum('ij,kl->ikl',c*inv3,ident)-3*np.einsum('ij,ijk,ijl->ikl',c*inv5,sep,sep)
    return B,G


def geometry(q,p:Parameters):
    """Dimensionless generalized q: [x/ds,z/ds,angle_i] (rad)."""
    n=p.n;ds=p.ds;theta=q[2:]
    dirs=np.column_stack((np.cos(theta),np.sin(theta)))
    local=np.vstack((np.zeros(2),np.cumsum(ds*dirs,axis=0)))
    nodes=local-local.mean(axis=0)+(ds*q[:2])[None,:]
    mids=(nodes[:-1]+nodes[1:])*.5
    # derivative of node coords w.r.t each angle in SI m/rad
    factors=(np.arange(n+1)[:,None]>np.arange(n)[None,:]).astype(float)-(n-np.arange(n))[None,:]/(n+1)
    perp=ds*np.column_stack((-np.sin(theta),np.cos(theta)))
    Jnode=np.zeros((n+1,2,n+2));Jnode[:,0,0]=ds;Jnode[:,1,1]=ds
    Jnode[:,:,2:]=(factors[:,:,None]*perp[None,:,:]).transpose(0,2,1)
    Jmid=(Jnode[:-1]+Jnode[1:])*.5
    # fixed-qdd centripetal acceleration from theta_dot^2
    return nodes,mids,Jnode,Jmid,factors


def magnet_load(q,p:Parameters,t:float,mids,Jmid,alpha_override=None):
    theta=q[2:];n=p.n
    beta=2*np.pi*(np.arange(n)+.5)/n+np.deg2rad(p.phase_deg)
    mom=p.segment_moment*np.column_stack((np.cos(theta+beta),np.sin(theta+beta)))
    deg=p.magnet_initial_deg+p.total_turn_deg*t/p.duration_s if alpha_override is None else alpha_override
    pt=np.column_stack((mids[:,0],np.zeros(n),mids[:,1]))
    center=(p.magnet_x_m,0.,-p.magnet_distance_m if p.magnet_z_m is None else p.magnet_z_m)
    B,G=cube_field_gradient(pt,center,deg,p.br_t)
    Bxz=B[:,[0,2]];Gxz=G[:,[0,2]][:,:,[0,2]]
    F=np.einsum('ijk,ik->ij',Gxz,mom)
    torque=mom[:,0]*Bxz[:,1]-mom[:,1]*Bxz[:,0]
    Q=np.einsum('ijk,ij->k',Jmid,F)
    Q[2:]+=torque
    return Q,Bxz,mom,F,torque,deg


def contact_load(nodes,Jnode,qd,p:Parameters,enable=True):
    dof=p.n+2
    if not enable:return np.zeros(dof),np.zeros((dof,dof)),0.,{'floor':0,'wall':0,'top':0},'free'
    kn=p.contact_kn;cn=p.contact_cn;mu=p.contact_mu
    x0=p.obstacle_x0_m;x1=x0+p.obstacle_width_m;h=p.obstacle_h
    radius=p.thickness_m/2
    Q=np.zeros(dof);K=np.zeros((dof,dof));maxpen=0.;counts={'floor':0,'wall':0,'top':0}
    for k,(x,z) in enumerate(nodes):
        j=Jnode[k];vel=j@qd
        cases=[]
        gap=radius-z
        if gap>0:cases.append((gap,np.array([0.,1.]),'floor'))
        if p.obstacle_enabled and x0-radius<x<x1+radius and z<h+radius:
            # node inside expanded rectangle: closest escape face.
            distances=(x-(x0-radius),(x1+radius)-x,(h+radius)-z)
            ix=int(np.argmin(distances))
            normal=np.array(([-1.,0.] if ix==0 else [1.,0.] if ix==1 else [0.,1.]))
            cases.append((max(0.,distances[ix]),normal,'wall' if ix<2 else 'top'))
        for pen,normal,label in cases:
            vn=float(np.dot(vel,normal))
            fn=max(0.,kn*pen-cn*min(vn,0.))
            tangent=np.array((-normal[1],normal[0]))
            vt=float(np.dot(vel,tangent))
            # smooth Coulomb dry friction, NOT rolling resistance law
            Ft=-mu*fn*np.tanh(vt/.001)*tangent
            Q+=j.T@(fn*normal+Ft)
            jac=j.T@normal
            K+=kn*np.outer(jac,jac)
            maxpen=max(maxpen,pen);counts[label]+=1
    label='obstacle wall' if counts['wall'] else 'obstacle top' if counts['top'] else 'floor' if counts['floor'] else 'free'
    return Q,K,maxpen,counts,label


def dynamic_step(q,qd,p,t,gravity=9.81,contact=True,magnet=True):
    """One linearly-implicit Euler inertial step: M(q) v+ = M(q)v+dt Q(q,v)
    with damping and positive contact/bending stiffness treated implicitly.
    M(q) is recomputed every step. Centripetal velocity terms are included.
    Contact is a penalty, so exact nonpenetration is not guaranteed.
    """
    n=p.n;dt=p.dt
    nodes,mids,Jnode,Jmid,factors=geometry(q,p)
    m=p.segment_mass;I=m*p.ds**2/12
    M=m*np.einsum('ijk,ijl->kl',Jmid,Jmid)
    M[2:,2:]+=np.eye(n)*I
    # rotational convective acceleration of segment midpoints
    centr=-p.ds*np.column_stack((np.cos(q[2:]),np.sin(q[2:])))*qd[2:,None]**2
    aconv_nodes=factors@centr
    aconv_mid=.5*(aconv_nodes[:-1]+aconv_nodes[1:])
    C=m*np.einsum('ijk,ij->k',Jmid,aconv_mid)
    Q=-C
    Q+=m*gravity*np.einsum('ijk,j->k',Jmid,np.array([0.,-1.]))
    delta=np.diff(q[2:]);kb=p.kb
    bend=np.zeros(n);bend[:-1]+=kb*delta;bend[1:]-=kb*delta
    Q[2:]+=bend
    K=np.zeros_like(M)
    for k in range(n-1):
        K[k+2,k+2]+=kb;K[k+3,k+3]+=kb;K[k+2,k+3]-=kb;K[k+3,k+2]-=kb
    # hydrodynamic/air/translational damping is a hypothesis, not measured.
    D=p.drag_linear*np.einsum('ijk,ijl->kl',Jmid,Jmid)
    D[2:,2:]+=p.drag_rot*np.eye(n)
    if magnet:Q+=magnet_load(q,p,t,mids,Jmid)[0]
    cQ,cK,pen,counts,label=contact_load(nodes,Jnode,qd,p,enable=contact)
    Q+=cQ;K+=cK
    # Q contains conservative & contact forces and C; damping is implicit.
    A=M+dt*D+(dt**2)*K
    rhs=M@qd+dt*Q
    newv=np.linalg.solve(A,rhs)
    newq=q+dt*newv
    return newq,newv,pen,counts,label


def solve_n52_inertial(v:dict):
    p=Parameters(
        n=16, thickness_m=float(v.get('thickness_mm',HU_2018_THICKNESS_M*1e3))*1e-3,
        E_pa=float(v.get('modulus_kpa',100))*1e3,
        Ms_a_m=float(v.get('magnetization_ka_m',60))*1e3,
        phase_deg=float(v.get('phase_deg',0)),
        magnet_distance_m=float(v.get('distance_mm',60))*1e-3,
        magnet_x_m=float(v.get('magnet_x_mm',0))*1e-3,
        magnet_z_m=float(v['magnet_z_mm'])*1e-3 if 'magnet_z_mm' in v else None,
        magnet_initial_deg=float(v.get('magnet_initial_deg',0)),
        obstacle_enabled=v.get('study_mode','physical_obstacle')!='physical_flat',
        total_turn_deg=float(v.get('turn_deg',360)),
        duration_s=float(v.get('duration_s',2)),
        obstacle_ratio=float(v.get('obstacle_ratio',10)),
        br_t=float(v.get('br_t',N52_BR_T)),
        dt=float(v.get('physical_dt_s',.001)),
        frames=int(v.get('physical_frames',101)),
    )
    if not 60<=p.magnet_distance_m*1e3<=130:raise ValueError('Outside validated magnet distance range')
    if not -130<=p.magnet_x_m*1e3<=130:raise ValueError('Magnet x offset outside [-130,130] mm')
    source_z=(-p.magnet_distance_m if p.magnet_z_m is None else p.magnet_z_m)
    if not -130<=source_z*1e3<=130:raise ValueError('Magnet height outside [-130,130] mm')
    if np.hypot(p.magnet_x_m,source_z)<.030:raise ValueError('Magnet center too close to the robot; adjust X/Z (>=30 mm)')
    if not 0<=p.Ms_a_m<=150000:raise ValueError('Magnetization must be 0..150 kA/m')
    if not 10<=p.obstacle_ratio<=30:raise ValueError('Obstacle height needs >=10t')
    if not .0002<=p.dt<=.003:raise ValueError('dt outside supported interval')
    n=p.n;theta=np.zeros(n)
    q=np.r_[0.,(p.thickness_m/2)/p.ds,theta]
    qd=np.zeros(n+2)
    # short stationary magnet pre-load to reduce instantaneous field shock,
    # then reset velocities; not a measured initialization of the real sheet.
    preload_steps=int(round(p.preload_s/p.dt))
    for i in range(preload_steps):
        q,qd,_,_,_=dynamic_step(q,qd,p,0,magnet=True)
    qd[:]=0.
    initial_x=float(q[0]*p.ds)
    frames=[];maxpen=0.;count_total={'floor':0,'wall':0,'top':0}
    peak=0.;crossed=False;clearance_t=None;above=False
    N=int(np.ceil(p.duration_s/p.dt));dt_actual=p.duration_s/N
    # place time-integrator on a grid that exactly reaches duration
    if abs(dt_actual-p.dt)>1e-14:
        p=Parameters(**{**p.__dict__,'dt':dt_actual})
    def snapshot(t):
        nonlocal peak,above,crossed,clearance_t
        nodes,mids,Jnode,Jmid,_=geometry(q,p)
        _,B,mom,F,torque,ang=magnet_load(q,p,t,mids,Jmid)
        zmax=float(nodes[:,1].max());peak=max(peak,zmax)
        radius=p.thickness_m/2
        x0=p.obstacle_x0_m;x1=x0+p.obstacle_width_m
        inarea=(nodes[:,0]>x0-radius)&(nodes[:,0]<x1+radius)
        if p.obstacle_enabled and np.any(inarea) and np.all(nodes[inarea,1]>=p.obstacle_h+radius-2e-5):above=True
        if above and float(nodes[:,0].min())>=x1+radius-2e-5 and not crossed:
            crossed=True;clearance_t=t
        contact_q,contact_k,pen,cc,lab=contact_load(nodes,Jnode,qd,p)
        # Whole-body lift requires every node above the resting surface.
        # Peak z of one curled tip is NOT evidence of a jump.
        whole_clearance=max(0.,float(nodes[:,1].min()-radius))
        airborne=whole_clearance>0.05e-3 and lab=='free'
        center=np.mean(nodes,axis=0)
        field_pos=np.linspace(0,n-1,5).astype(int)
        m0=max(p.segment_moment,1e-30)
        return {
            't_s':round(float(t),5), 'magnet_deg':round(ang,5),
            'body_deg':round(float(np.rad2deg(np.mean(q[2:]))),5),
            'x_mm':round(float((center[0]-initial_x)*1e3),6),
            'z_mm':round(float(center[1]*1e3),6),
            'vx_mm_s':round(float(qd[0]*p.ds*1e3),5),
            'vz_mm_s':round(float(qd[1]*p.ds*1e3),5),
            'end_to_end_mm':round(float(np.linalg.norm(nodes[-1]-nodes[0])*1e3),6),
            'max_joint_deg':round(float(np.max(np.abs(np.diff(np.rad2deg(q[2:]))))),4),
            'nodes_mm':np.round(nodes*1e3,6).tolist(),
            'field':[{'x':round(float(mids[i,0]*1e3),6),
                      'y':0.,'z':round(float(mids[i,1]*1e3),6),
                      'bx':round(float(B[i,0]*1e3),6),'bz':round(float(B[i,1]*1e3),6),
                      'bmag':round(float(np.linalg.norm(B[i])*1e3),6)} for i in field_pos],
            'profile':[{'x':round(float(mids[i,0]*1e3),6),
                        'z':round(float(mids[i,1]*1e3),6),
                        'mx':round(float(mom[i,0]/m0),6),'mz':round(float(mom[i,1]/m0),6)} for i in range(n)],
            'force_x_uN':round(float(np.sum(F[:,0])*1e6),5),
            'force_z_uN':round(float(np.sum(F[:,1])*1e6),5),
            'B_mean_mT':round(float(np.mean(np.linalg.norm(B,axis=1))*1e3),6),
            'lift_gradient_t_m':None,'drive_gradient_t_m':None,'bend_field_mt':None,
            'contact':lab,'penetration_mm':round(float(pen*1e3),6),
            'whole_sheet_clearance_mm':round(whole_clearance*1e3,6),
            'airborne':bool(airborne)
        }
    frames.append(snapshot(0.))
    record_idx=set(np.rint(np.linspace(0,N,p.frames)).astype(int).tolist())
    for step in range(1,N+1):
        t=(step-1)*p.dt
        q,qd,_,cc,label=dynamic_step(q,qd,p,t)
        for key in count_total:count_total[key]+=cc[key]
        if not np.isfinite(q).all() or not np.isfinite(qd).all():
            raise RuntimeError('Inertial solver developed nonfinite state')
        # fail-fast instead of generating misleading runaway poses
        if np.max(np.abs(q[2:]))>100 or np.max(np.abs(q[:2]))>1e5:
            raise RuntimeError('Inertial solver unstable for this parameter set')
        if step in record_idx:frames.append(snapshot(step*p.dt))
    ee=np.array([fr['end_to_end_mm'] for fr in frames])
    pen=max(fr['penetration_mm'] for fr in frames)
    bmax=max(fr['B_mean_mT'] for fr in frames)
    return {'study':'physical_obstacle' if p.obstacle_enabled else 'physical_flat',
            'model':'Step 4D - inertial 16-link planar sheet, finite-N52 cube field, compliant contact',
            'mode':'HARDWARE-CONSTRAINED NUMERICAL MODEL — UNCALIBRATED; NOT AN EXPERIMENTAL RESULT',
            'parameter_provenance':parameter_provenance(v),
            'geometry':{'length_mm':p.length_m*1e3,'width_mm':p.width_m*1e3,
                        'thickness_mm':p.thickness_m*1e3,'cube_side_mm':CUBE_SIDE_M*1e3,
                        'obstacle_height_mm':p.obstacle_h*1e3 if p.obstacle_enabled else 0.,
                         'magnet_center_x_mm':round(p.magnet_x_m*1e3,4),
                         'magnet_center_z_mm':round(source_z*1e3,4),
                         'magnet_initial_deg':p.magnet_initial_deg,
                        'obstacle_x0_mm':p.obstacle_x0_m*1e3,
                        'obstacle_x1_mm':(p.obstacle_x0_m+p.obstacle_width_m)*1e3},
            'results':{'travel_mm':frames[-1]['x_mm'],'final_body_deg':frames[-1]['body_deg'],
                       'min_end_to_end_mm':float(ee.min()),'max_end_to_end_mm':float(ee.max()),
                       'max_B_mT':bmax,'crossing':bool(crossed),
                       'crossing_status':('Cleared in this model' if crossed else 'Not cleared in this model') if p.obstacle_enabled else 'Flat surface: no obstacle',
                       'clearance_time_s':round(clearance_t,5) if clearance_t is not None else None,
                       'peak_height_mm':round(peak*1e3,6),
                       'max_contact_penetration_mm':pen,
                       'weight_uN':round(p.mass*9.81*1e6,5),
                       'max_abs_vz_mm_s':max(abs(fr['vz_mm_s']) for fr in frames),
                       'max_joint_deg':max(fr['max_joint_deg'] for fr in frames),
                       'airborne_frames':sum(int(fr['airborne']) for fr in frames),
                       'max_whole_sheet_clearance_mm':max(fr['whole_sheet_clearance_mm'] for fr in frames),
                       'real_field_source':'uniformly magnetized finite N52 cube, 4x4 surface-charge quadrature',
                       'inertia_included':True,
                       'field_gradient_programmed':False,
                       'no_free_lift_pulse':True},
            'frames':frames,
            'limitations':[
                'Nominal N52 Br and 19.05 mm cube dimensions, not measured field; finite-surface-charge quadrature is approximate.',
                'Assumed uniform cube magnetization and rigid rotation about y; actual servo speed and mounted polarity not tested.',
                '3.7 x 1.5 x 0.185 mm baseline is from Hu et al. (2018), Fig. 1a; actual course sample unmeasured. E, magnetization magnitude, density, damping, friction and contact stiffness are assumptions.',
                'Inertia is integrated by a linearly implicit Euler step with lagged configuration mass matrix; numerical damping and dt dependence remain.',
                'Inextensible segmented planar beam: no sheet self-contact, twisting, 3D motion, fluid coupling, magnetic hysteresis, or measured impact elasticity.',
                'Penalty contact is approximate and may allow penetration. Collision resolution is not exact.',
                'Actuator position is fixed while cube turns. X/Y servos do not independently generate field-gradient commands.',
                'Signed magnet-center X/Z and pole direction are user-entered, not automatically calibrated from photographs.',
                'A failed crossing is informative only under assumed properties; success would not establish physical feasibility.'
            ]}
