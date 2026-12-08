#!/usr/bin/env python3
"""ME696 v1.4 — grounded initial state and 12-link multi-sample contact transient.

Reuses exact v1.2 mass/kinematics and v1.3 distributed magnetic generalized forces.
NO collision-free obstacle crossing is claimed.  Internal units SI.

Static equilibrium: minimize bend+gravity+magnetic+unilateral contact penalty
with node0 horizontal coordinate fixed (idealized stiction). A reaction check
estimates whether the required horizontal force lies inside Coulomb bound.

Dynamic contact: Kelvin-Voigt normal forces at 13 nodes + 12 midpoints,
regularized tangential friction. Optional gross-stiction hold on q[0] when all
sample contacts are active and the requisite global constraint reaction passes
its friction bound. This is an exploratory contact model, not a contact-
complementarity solution; it has no rolling law or exact finite-width contact.
"""
import argparse, csv, json, math
from pathlib import Path
import numpy as np
from scipy.optimize import minimize, least_squares
from scipy.linalg import solve
from _segmented_dynamics_v12_reference import Parameters
from segmented_magnetic_v13 import MagneticallyActuatedStrip, MagneticParameters


class GroundedJump(MagneticallyActuatedStrip):
    def contact_samples(self,q,v):
        nodes,centers,jc,_=self.configuration(q,v)
        jn=self.node_jacobians(q)
        return np.vstack((nodes,centers)),np.concatenate((jn,jc),axis=0)

    def ground_potential_gradient(self,q):
        pts,j=self.contact_samples(q,np.zeros(self.nd))
        depth=np.maximum(self.p.radius-pts[:,1],0.)
        energy=.5*self.p.kn*np.dot(depth,depth)
        gradient=-self.p.kn*np.einsum('s,si->i',depth,j[:,1,:])
        return energy,gradient,float(np.max(depth))

    def energy_gradient(self,q,field):
        nodes,centers,jc,_=self.configuration(q)
        U_mag,Q,_=self.magnetic_energy_force(q,field)
        Uc,gc,_=self.ground_potential_gradient(q)
        E=self.bending_energy(q)+self.p.link_mass*self.p.gravity*float(np.sum(centers[:,1]))+U_mag+Uc
        gradient=self.bending_gradient(q)+self.p.link_mass*self.p.gravity*np.sum(jc[:,1,:],axis=0)-Q+gc
        return E,gradient

    def equilibrate(self,seed=None,field=None,maxiter=3000):
        if field is None: field=self.commanded_angle(0.,'no_switch')
        if seed is None:
            seed=self.initially_straight(z0=self.p.radius)
            seed[2:]=np.linspace(-.4,.4,self.p.n)
        seed=np.array(seed,dtype=float)
        # Shift to a zero-penetration initial height before minimization.
        samples,_=self.contact_samples(seed,np.zeros(self.nd))
        seed[1]+=max(0.,self.p.radius-np.min(samples[:,1]))
        x_fixed=float(seed[0]); scale=np.r_[.001,np.ones(self.p.n)]; energyscale=1e-8
        def f(y):
            q=np.r_[x_fixed,y*scale]
            E,g=self.energy_gradient(q,field)
            return E/energyscale,g[1:]*scale/energyscale
        y0=seed[1:]/scale
        result=minimize(f,y0,method='L-BFGS-B',jac=True,
                        options={'maxiter':maxiter,'ftol':1e-13,'gtol':1e-7,'maxls':40})
        # Polish stationarity directly: optimizer success alone can hide large
        # angular accelerations because mechanical energies are extremely small.
        polished=least_squares(lambda y:f(y)[1],result.x,max_nfev=350,
                               xtol=1e-12,ftol=1e-12,gtol=1e-12)
        q=np.r_[x_fixed,polished.x*scale]
        # avoid numerical convergence claims without force residual reporting
        E,g=self.energy_gradient(q,field)
        qc,N,pen=self.ground_force(q,np.zeros(self.nd))
        qfree=np.zeros(self.nd)
        qfree[1:]=g[1:]
        required_stiction=float(g[0]); bound=float(self.p.mu*N)
        M=self.mass_matrix(q)
        acc=solve(M,-g,assume_a='pos',check_finite=False)
        r={'optimizer_success':bool(result.success),'optimizer_message':str(result.message),
           'optimizer_iterations':int(result.nit),'polish_success':bool(polished.success),
           'polish_message':str(polished.message),'energy_J':float(E),
           'fixed_node0_x_m':x_fixed,'equilibrium_gradient_norm_scaled':float(np.linalg.norm(g[1:]*scale/energyscale)),
           'max_free_coordinate_force_residual_N_or_Nm':float(np.max(np.abs(g[1:]))),
           'required_horizontal_stiction_N':required_stiction,'available_friction_bound_N':bound,
           'required_stiction_within_bound':bool(abs(required_stiction)<=bound+1e-14),
           'max_penetration_mm':1000*pen,'total_normal_reaction_N':N,
           'max_free_acceleration_unconstrained_m_s2_or_rad_s2':float(np.max(abs(acc[1:]))),
           'max_hinge_angle_deg':float(np.max(abs(np.diff(q[2:])))*180/math.pi),
           'max_bending_outer_fiber_strain_proxy':float(self.p.radius*np.max(abs(np.diff(q[2:])))/self.p.link_length)}
        return q,r

    def ground_force(self,q,v):
        p=self.p
        pts,j=self.contact_samples(q,v)
        vel=np.einsum('sci,i->sc',j,v)
        depth=np.maximum(p.radius-pts[:,1],0.)
        N=np.maximum(p.kn*depth-p.cn*vel[:,1],0.)
        N=np.where(depth>0,N,0.)
        Ft=-p.mu*N*np.tanh(vel[:,0]/p.slip_speed)
        force=np.column_stack((Ft,N))
        Q=np.einsum('sci,sc->i',j,force)
        return Q,float(np.sum(N)),float(np.max(depth))

    def acceleration_ground(self,q,v,field,stiction=True):
        p=self.p
        _,_,jc,jdotv=self.configuration(q,v)
        M=self.mass_matrix(q)
        f=-p.link_mass*np.einsum('kci,kc->i',jc,jdotv)
        f-=self.bending_gradient(q)
        f-=p.link_mass*p.gravity*np.sum(jc[:,1,:],axis=0)
        _,Qm,_=self.magnetic_energy_force(q,field)
        f+=Qm
        if p.bending_damping:
            dd=np.diff(v[2:]);f[2:-1]+=p.bending_damping*dd;f[3:]-=p.bending_damping*dd
        Qc,N,pen=self.ground_force(q,v)
        f+=Qc
        # Hold node-0 x only when compatible with ground Coulomb capacity.
        # v[0] MUST initially be ~0 for the imposed constraint.
        # Reactions in this approximation are NOT locally distributed.
        if stiction and N>0 and abs(v[0])<1e-7:
            acc_free=solve(M[1:,1:],f[1:],assume_a='pos',check_finite=False)
            rx=float(M[0,1:]@acc_free-f[0])
            if abs(rx)<=p.mu*N:
                acc=np.r_[0.,acc_free]
                return acc,N,pen,rx,True
        acc=solve(M,f,assume_a='pos',check_finite=False)
        return acc,N,pen,0.,False

    def rk4_ground(self,s,t,dt,case,stiction=True):
        def fun(state,tt):
            q,v=np.split(state,2)
            a,_,_,_,held=self.acceleration_ground(q,v,self.commanded_angle(tt,case),stiction)
            return np.r_[v,a]
        k1=fun(s,t);k2=fun(s+.5*dt*k1,t+.5*dt)
        k3=fun(s+.5*dt*k2,t+.5*dt);k4=fun(s+dt*k3,t+dt)
        out=s+dt*(k1+2*k2+2*k3+k4)/6
        return out


def simulate(model,q0,case,dt,duration,log_every=1):
    n=int(round(duration/dt));s=np.r_[q0,np.zeros(model.nd)]
    trace=[];poses=[];peak_pen=0.; max_up_speed=-1e99; start_com=None; highest_com=-1e99
    detached_duration=0.; airborne_start=None;flight_windows=[]
    for k in range(n+1):
        t=k*dt
        q,v=np.split(s,2)
        nodes,centers,_,_=model.configuration(q,v)
        pts,j=model.contact_samples(q,v)
        gap=float(np.min(pts[:,1])-model.p.radius)
        _,N,pen,rx,held=model.acceleration_ground(q,v,model.commanded_angle(t,case))
        com=np.mean(centers,axis=0)
        # use equal segment-center jacobians for center-of-mass velocity
        jc=model.configuration(q)[2]
        vcom=np.mean(np.einsum('kci,i->kc',jc,v),axis=0)
        if start_com is None: start_com=com.copy()
        max_up_speed=max(max_up_speed,float(vcom[1]));highest_com=max(highest_com,float(com[1]))
        peak_pen=max(peak_pen,pen)
        airborne=gap>5e-6 and N<1e-10
        if airborne and airborne_start is None: airborne_start=t
        if not airborne and airborne_start is not None:
            flight_windows.append([airborne_start,t]); airborne_start=None
        if k%log_every==0 or k==n:
            trace.append([case,t,math.degrees(model.commanded_angle(t,case)),com[0]*1e3,com[1]*1e3,
                          vcom[0],vcom[1],gap*1e3,N,pen*1e3,rx,held,float(np.max(nodes[:,1]+model.p.radius))*1e3])
            if k%(max(1,n//10))==0 or k==n:poses.append((t,nodes.copy()))
        if k<n:
            s=model.rk4_ground(s,t,dt,case)
            if not np.all(np.isfinite(s)) or np.max(np.abs(s[2:model.nd]))>1e4:
                raise RuntimeError(f'Unstable state at {t*1000:.5f} ms: shorten dt')
    if airborne_start is not None:flight_windows.append([airborne_start,n*dt])
    q,v=np.split(s,2);nodes,centers,_,_=model.configuration(q)
    return {'case':case,'duration_ms':duration*1e3,'dt_us':dt*1e6,
            'com_delta_x_mm':float((np.mean(centers[:,0])-start_com[0])*1e3),
            'com_delta_z_mm':float((np.mean(centers[:,1])-start_com[1])*1e3),
            'peak_com_z_mm':highest_com*1e3,'maximum_com_upward_speed_m_s':max_up_speed,
            'peak_contact_penetration_mm':peak_pen*1e3,
            'whole_strip_flight_windows_s':flight_windows,
            'complete_obstacle_traversal':False},trace,poses


def main(out,figures,dt=2e-6,duration=0.0004,contact_kn=2000.,fast_switch_s=0.001,include_servo=True):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out,figures=Path(out),Path(figures);out.mkdir(parents=True,exist_ok=True);figures.mkdir(parents=True,exist_ok=True)
    p=Parameters(kn=contact_kn,cn=.005,bending_damping=2e-11)
    mp=MagneticParameters(switch_duration_s=fast_switch_s)
    model=GroundedJump(p,mp)
    seed=model.initially_straight(.001)
    seed[2:]=np.linspace(-.65,.65,p.n)
    q0,equilibrium=model.equilibrate(seed)
    nodes,centers,_,_=model.configuration(q0)
    figshape,axshape=plt.subplots(figsize=(5.2,5.0))
    axshape.plot(nodes[:,0]*1e3,nodes[:,1]*1e3,'o-',label='Static 12-link equilibrium',markersize=3)
    axshape.axhline(0,color='k',lw=1,label='Ground')
    axshape.set(xlabel='x [mm]',ylabel='z [mm]',title='v1.4 initial equilibrium (uniform magnetization)')
    axshape.axis('equal'); axshape.grid(alpha=.2);axshape.legend(fontsize=8)
    figshape.tight_layout();figshape.savefig(figures/'v14_initial_shape.png',dpi=150);plt.close(figshape)
    equilibrium['initial_com_z_mm']=float(np.mean(centers[:,1])*1e3)
    equilibrium['initial_shape_note']='Optimized straight / upright pose under assumed uniform tangent-aligned magnetization; no curled ground-impact configuration found'
    cases=['no_switch','rapid_switch']+(['servo_rate'] if include_servo else [])
    data={};allrows=[]; fig,axs=plt.subplots(1,2,figsize=(11,4.2))
    for case in cases:
        summary,rows,poses=simulate(model,q0,case,dt,duration)
        data[case]=summary;allrows.extend(rows)
        axs[0].plot([r[1]*1e3 for r in rows],[r[4] for r in rows],label=case)
        axs[1].plot([r[1]*1e3 for r in rows],[r[9] for r in rows],label=case)
        print(case, 'COM_z_peak_mm=',round(summary['peak_com_z_mm'],6),'penetration_mm=',round(summary['peak_contact_penetration_mm'],6),'flight=',summary['whole_strip_flight_windows_s'])
    axs[0].set(xlabel='Time [ms]',ylabel='COM z [mm]',title='Grounded segmented magnetic response')
    axs[1].set(xlabel='Time [ms]',ylabel='Maximum floor penetration [mm]',title='Contact model diagnostic')
    for ax in axs:ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.tight_layout();fig.savefig(figures/'v14_ground_response.png',dpi=150);plt.close(fig)
    with (out/'v14_trace.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['case','time_s','field_angle_deg','COM_x_mm','COM_z_mm','COM_vx_m_s','COM_vz_m_s','min_floor_gap_mm','normal_reaction_N','max_floor_penetration_mm','stiction_reaction_N','stiction_held','max_upper_surface_mm']);w.writerows(allrows)
    (out/'v14_initial_equilibrium.json').write_text(json.dumps(equilibrium,indent=2)+'\n')
    result={'version':'1.4','n_segments':p.n,'initial_equilibrium':equilibrium,'cases':data,
            'model_status':'experimental penalty-contact and global stiction; NOT force-certified takeoff',
            'obstacle_traversal_demonstrated':False,'notes':['Static x coordinate fixed during initial equilibrium; friction bound checked but local friction complementarity not solved',
             'Unilateral Kelvin-Voigt contact at node/midpoint samples with penalty penetration',
             'Hypothetical 1 ms field switch not achievable by measured continuous rotation servo',
             'Materials, magnetization and contact coefficients assumed, not measured',
             'No obstacle clearance claim; test with improved contact mechanics after convergence']}
    (out/'v14_summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print('EQUILIBRIUM:',json.dumps(equilibrium,indent=2))
    print('SAVED',out/'v14_summary.json',figures/'v14_ground_response.png')
    return result

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',default='04_Obstacle_Traversal/results/v14_ground')
    ap.add_argument('--figures',default='04_Obstacle_Traversal/figures/v14_ground')
    ap.add_argument('--dt',type=float,default=2e-6)
    ap.add_argument('--duration',type=float,default=4e-4)
    ap.add_argument('--contact-kn',type=float,default=2000.)
    ap.add_argument('--fast-switch-s',type=float,default=.001)
    ap.add_argument('--no-servo',action='store_true')
    a=ap.parse_args()
    main(a.out,a.figures,a.dt,a.duration,a.contact_kn,a.fast_switch_s,not a.no_servo)
