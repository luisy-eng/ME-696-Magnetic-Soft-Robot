#!/usr/bin/env python3
"""ME696 v1.9: self-contact-consistent static equilibrium & constitutive sensitivity.

Geometrically exact link kinematics; a phenomenological quartic rotational
hinge stiffening term. NOT a measured hyperelastic material law. Baseline
h=0 retains v1.8 linear hinge constitutive relationship. All SI units.
"""
import argparse, csv, json, math
from pathlib import Path
import numpy as np
from _segmented_dynamics_v12_reference import Parameters
from segmented_magnetic_v13 import MagneticParameters
from segmented_impact_v17 import equilibrium_from_v16_geometry, json_safe
from segmented_selfcontact_v18 import FiniteThicknessStrip, sim

class ContactEquilibratedStrip(FiniteThicknessStrip):
    def __init__(self,*args,hardening=0.,**kwargs):
        super().__init__(*args,**kwargs)
        self.hardening=float(hardening)
        if self.hardening<0:raise ValueError('hardening must be nonnegative')

    def bending_energy(self,q):
        d=np.diff(q[2:]); k=self.p.hinge_k
        return float(.5*k*np.sum(d*d)+.25*k*self.hardening*np.sum(d**4))

    def bending_gradient(self,q):
        # derivative of the exact energy above; no contact energy included here.
        d=np.diff(q[2:]); moment=self.p.hinge_k*(d+self.hardening*d**3)
        g=np.zeros(self.nd);g[2:-1]-=moment;g[3:]+=moment
        return g


def static_audit(model,q,diag,strain_limit=.15):
    field=model.commanded_angle(0.,'no_switch')
    E,g=model.energy_gradient(q,field)
    sc=model.self_contacts(q)
    _,normal,penetration=model.ground_force(q,np.zeros(model.nd))
    scale=np.r_[.001,np.ones(model.p.n)]
    r=float(np.linalg.norm(g[1:]*scale/1e-8))
    strain=float(model.p.radius*np.max(np.abs(np.diff(q[2:])))/model.p.link_length)
    return {'gradient_norm_scaled':r,'optimizer_reported_norm_scaled':diag['equilibrium_gradient_norm_scaled'],
            'max_ground_penetration_mm':penetration*1e3,
            'max_self_overlap_mm':sc['max_overlap_m']*1e3,
            'min_self_clearance_mm':sc['min_clearance_m']*1e3,
            'max_hinge_deg':float(np.rad2deg(np.max(np.abs(np.diff(q[2:]))))),
            'bending_strain_proxy':strain,'bending_screen_pass':bool(strain<=strain_limit),
            'friction_bound_pass':bool(abs(g[0])<=model.p.mu*normal+1e-14),
            'normal_force_N':normal,'stationary_screen_pass':bool(r<1e-4 and penetration<5e-6),
            'self_contact_screen_pass':bool(sc['max_overlap_m']<1e-6),
            'self_contact_force_magnitude_N_generalized':float(np.linalg.norm(sc['Q'])),'total_energy_J':E}


def run(out,figures,geometry,pattern='harmonic_minus90',hardening=0.,duration=.002,dt=8e-6,
        self_kn=1500.,self_cn=.001,maxiter=1300,strain_limit=.15):
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out=Path(out);figures=Path(figures);out.mkdir(parents=True,exist_ok=True);figures.mkdir(parents=True,exist_ok=True)
    p=Parameters(kn=2000.,cn=.005,bending_damping=2e-11)
    mp=MagneticParameters(switch_duration_s=.001)
    m=ContactEquilibratedStrip(p,mp,pattern,self_kn,self_cn,hardening=hardening)
    q_old,_=equilibrium_from_v16_geometry(m,geometry)
    old=static_audit(m,q_old,{'equilibrium_gradient_norm_scaled':float('nan')},strain_limit)
    q,diag=m.equilibrate(q_old,maxiter=maxiter)
    new=static_audit(m,q,diag,strain_limit)
    # The optimizer may select another branch. Report both, never silently assume same.
    nodes_old=m.configuration(q_old)[0];nodes=m.configuration(q)[0]
    shape_difference=float(np.max(np.linalg.norm(nodes-nodes_old,axis=1))*1e3)
    print('INITIAL_STATIC',json.dumps({'old':old,'new':new,'shape_change_mm':shape_difference},default=json_safe),flush=True)
    cases={};rows=[]
    for case in ['no_switch','rapid_switch','servo_rate']:
        result,trace=sim(m,q,case,dt,duration,strain_limit)
        cases[case]=result;rows.extend([[pattern,hardening]+r for r in trace])
        print('CASE',case,'flight',result['numerical_liftoff'],'strain',round(result['maximum_strain_proxy'],4),
              'max_self_overlap_mm',round(result['maximum_self_overlap_mm'],6),'dz_mm',round(result['delta_com_z_mm'],6),flush=True)
    # Illustrative constitutive sensitivity only: no material testing to fit hardening.
    summary={'version':'1.9','pattern':pattern,'hardening_dimensionless':hardening,
             'constitutive_description':'geometrically exact rigid links + quartic phenomenological hinge hardening; not hyperelastic material calibration',
             'equilibrated_with_self_contact':True,'old_static':old,'new_static':new,
             'max_initial_shape_change_mm':shape_difference,'equilibrium_diagnostics':diag,
             'cases':cases,'physically_certified_jump':False,'obstacle_traversal':False,
             'limitations':['Moment-curvature relation is a surrogate; material response unmeasured',
                            'No complete contact complementarity or physically calibrated friction',
                            'Contact pair i,i+2 can overestimate thickness clashes',
                            'Fast field-switch is hypothetical for servo hardware',
                            'Potential local minima and branch-selection effects',
                            'No obstacle geometry or experimental validation']}
    (out/'v19_summary.json').write_text(json.dumps(summary,indent=2,default=json_safe)+'\n')
    with (out/'v19_trace.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['pattern','hardening','case','time_s','com_x_mm','com_z_mm','vcom_z_m_s','min_ground_gap_mm',
             'ground_normal_N','max_ground_pen_mm','min_self_gap_mm','max_self_overlap_mm','active_self_pairs',
             'max_strain_proxy','airborne','cumulative_ground_impulse_Ns','cumulative_self_impulse_Ns']);w.writerows(rows)
    fig,ax=plt.subplots(1,3,figsize=(13,4))
    ax[0].plot(nodes_old[:,0]*1e3,nodes_old[:,1]*1e3,'o--',label='v1.6 (without self-contact)')
    ax[0].plot(nodes[:,0]*1e3,nodes[:,1]*1e3,'o-',label='v1.9 self-contact equilibrium')
    ax[0].axhline(0,color='black',lw=.6);ax[0].set_aspect('equal',adjustable='datalim');ax[0].legend(fontsize=7)
    for case in cases:
        rr=[r for r in rows if r[2]==case]
        t=np.array([r[3]*1e3 for r in rr]);ax[1].plot(t,[r[5] for r in rr],label=case)
        ax[2].plot(t,[r[13] for r in rr],label=case)
    ax[2].axhline(strain_limit,ls='--',c='red',label='assumed strain screen')
    for axis,title,y in zip(ax,['Initial shape','Center of mass height','Bending strain proxy'],['z [mm]','COM z [mm]','strain']):
        axis.set_title(title);axis.set_ylabel(y);axis.grid(alpha=.25)
    ax[0].set_xlabel('x [mm]');ax[1].set_xlabel('time [ms]');ax[2].set_xlabel('time [ms]');ax[1].legend(fontsize=7)
    fig.suptitle('v1.9 contact-consistent equilibrium / uncalibrated hinge model');fig.tight_layout()
    fig.savefig(figures/'v19_equilibrium_and_response.png',dpi=140);plt.close(fig)
    return summary

if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--out',default='04_Obstacle_Traversal/results/v19_contact_equilibrium')
    a.add_argument('--figures',default='04_Obstacle_Traversal/figures/v19_contact_equilibrium')
    a.add_argument('--geometry',default='04_Obstacle_Traversal/results/v16_curled_takeoff/v16_equilibrium_nodes.csv')
    a.add_argument('--pattern',default='harmonic_minus90',choices=['harmonic_minus90','harmonic_45','harmonic_0'])
    a.add_argument('--hardening',type=float,default=0.)
    a.add_argument('--duration',type=float,default=.002)
    a.add_argument('--dt',type=float,default=8e-6)
    a.add_argument('--self-kn',type=float,default=1500.)
    a.add_argument('--self-cn',type=float,default=.001)
    a.add_argument('--maxiter',type=int,default=1300)
    a.add_argument('--strain-limit',type=float,default=.15)
    p=a.parse_args();run(p.out,p.figures,p.geometry,p.pattern,p.hardening,p.duration,p.dt,p.self_kn,p.self_cn,p.maxiter,p.strain_limit)
    print('NOT A CERTIFIED JUMP OR TRAVERSAL')
