#!/usr/bin/env python3
"""ME696 v1.5: 12-link material-frame magnetization pattern & grounded equilibrium screen.

The paper-based harmonic magnetic direction in the MATERIAL frame is
beta(s)=2*pi*s/L + beta_R; in the lab frame it rotates with the local link
orientation theta(s). The paper's electromagnetic system is NOT the user's
rotating permanent-magnet/servo assembly. Results are candidate equilibria,
not calibrated sample predictions or obstacle crossing.

Dependencies: preinstalled v1.2/v1.3/v1.4 sources in this model directory.
"""
import argparse, csv, json, math
from pathlib import Path
from dataclasses import replace
import numpy as np
from segmented_magnetic_v13 import MagneticParameters
from segmented_ground_takeoff_v14 import GroundedJump
from _segmented_dynamics_v12_reference import Parameters

PATTERNS = ('uniform','alternating','harmonic_45','harmonic_minus90','harmonic_0')

class PatternedGroundedStrip(GroundedJump):
    def __init__(self, p=None, mp=None, pattern='harmonic_45'):
        if pattern not in PATTERNS: raise ValueError(f'Unknown pattern: {pattern}')
        super().__init__(p or Parameters(kn=2000.,cn=.005,bending_damping=2e-11),mp or MagneticParameters())
        self.pattern=pattern
        s=(np.arange(self.p.n)+.5)/self.p.n
        if pattern=='uniform': self.material_angles=np.zeros(self.p.n)
        elif pattern=='alternating': self.material_angles=np.pi*(np.arange(self.p.n)%2)
        elif pattern=='harmonic_45': self.material_angles=2*np.pi*s+np.deg2rad(45.)
        elif pattern=='harmonic_minus90': self.material_angles=2*np.pi*s-np.pi/2
        elif pattern=='harmonic_0': self.material_angles=2*np.pi*s
        self.moment_abs=self.mp.magnetization_A_per_m*self.p.width*self.p.thickness*self.p.link_length

    def magnetic_energy_force(self,q,field_angle_rad):
        _,centers,j,_=self.configuration(q)
        a=q[2:]+self.material_angles
        magdir=np.column_stack((np.cos(a),np.sin(a)))
        tangent=np.column_stack((-np.sin(a),np.cos(a)))
        moment=self.moment_abs*magdir
        B,grad=self.field_and_gradient(centers,field_angle_rad)
        U=-float(np.sum(moment*B))
        F=np.einsum('kij,ki->kj',grad,moment)
        torques=self.moment_abs*np.einsum('ki,ki->k',tangent,B)
        Q=np.einsum('kci,kc->i',j,F)
        Q[2:]+=torques
        return U,Q,{'mean_B_T':float(np.mean(np.linalg.norm(B,axis=1))),
                     'magnetic_force_x_N':float(np.sum(F[:,0])),
                     'magnetic_force_z_N':float(np.sum(F[:,1]))}

def initial_seeds(model):
    p=model.p
    # Independent starting basins. None has a prescribed final equilibrium.
    seeds={}
    straight=model.initially_straight(z0=p.radius)
    straight[2:]=0.
    seeds['horizontal']=straight
    upright=straight.copy();upright[2:]=np.pi/2
    seeds['upright']=upright
    n=p.n
    for curvature in (0.75,1.5,-1.5,3.0,-3.0):
        q=straight.copy();q[2:]=np.linspace(np.pi/2-curvature/2,np.pi/2+curvature/2,n)
        # shift z to zero penetration
        pts,_=model.contact_samples(q,np.zeros(model.nd));q[1]+=max(0.,p.radius-np.min(pts[:,1]))
        seeds[f'arc_{curvature:+g}']=q
    return seeds

def equilibrium_metrics(model,q,diag,seed_name):
    nodes,centers,_,_=model.configuration(q)
    diff=np.diff(q[2:]);
    L=p=model.p.link_length
    # Nominal centerline curvature proxy is max angle change per link.
    return {
        'pattern':model.pattern,'seed':seed_name,
        'converged':bool(diag['optimizer_success'] and diag['polish_success']),
        'energy_J':float(diag['energy_J']),
        'max_abs_hinge_deg':float(np.degrees(np.max(abs(diff)))),
        'total_abs_turn_deg':float(np.degrees(np.sum(abs(diff)))),
        'end_to_end_mm':float(np.linalg.norm(nodes[-1]-nodes[0])*1e3),
        'com_z_mm':float(np.mean(centers[:,1])*1e3),
        'max_surface_height_mm':float(np.max(nodes[:,1]+model.p.radius)*1e3),
        'min_centerline_gap_mm':float((np.min(nodes[:,1])-model.p.radius)*1e3),
        'bending_energy_J':float(model.bending_energy(q)),
        'strain_proxy':float(model.p.radius*np.max(abs(diff))/L),
        'max_contact_penetration_mm':float(diag['max_penetration_mm']),
        'free_force_residual_scaled':float(diag['equilibrium_gradient_norm_scaled']),
        'friction_bound_pass':bool(diag['required_stiction_within_bound']),
        'shape_width_mm':float(np.ptp(nodes[:,0])*1e3),
        'node0_x_mm':float(q[0]*1e3),
        'fixed_x_stiction_idealization':True,
    }

def screen(out,figures,patterns=PATTERNS,maxiter=1600,seed_limit=4):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out=Path(out);figures=Path(figures);out.mkdir(parents=True,exist_ok=True);figures.mkdir(parents=True,exist_ok=True)
    rows=[];geometry=[];best=[]
    for name in patterns:
        model=PatternedGroundedStrip(pattern=name)
        field=model.commanded_angle(0.,'no_switch')
        group=[]
        for seed_name,seed in list(initial_seeds(model).items())[:seed_limit]:
            try:
                q,diag=model.equilibrate(seed,field,maxiter=maxiter)
                result=equilibrium_metrics(model,q,diag,seed_name)
                accepted=(result['free_force_residual_scaled']<1e-5 and result['friction_bound_pass'] and
                           result['max_contact_penetration_mm']<0.005 and np.isfinite(result['energy_J']))
                result['accepted_stationary']=bool(accepted)
                if accepted: group.append((result,q))
                for i,p in enumerate(model.configuration(q)[0]):geometry.append([name,seed_name,i,p[0]*1e3,p[1]*1e3])
            except Exception as e:
                result={'pattern':name,'seed':seed_name,'accepted_stationary':False,'error':str(e)}
            rows.append(result)
            print(f"{name:17s} {seed_name:12s} accepted={result['accepted_stationary']} "
                  f"hinge_deg={result.get('max_abs_hinge_deg',float('nan')):.2f} "
                  f"energy_J={result.get('energy_J',float('nan')):.3g}",flush=True)
        if group:
            selected,q=min(group,key=lambda x:x[0]['energy_J'])
            best.append((selected,q,model))
    columns=['pattern','seed','accepted_stationary','converged','energy_J','max_abs_hinge_deg',
             'total_abs_turn_deg','end_to_end_mm','com_z_mm','max_surface_height_mm',
             'min_centerline_gap_mm','bending_energy_J','strain_proxy','max_contact_penetration_mm',
             'free_force_residual_scaled','friction_bound_pass','shape_width_mm','node0_x_mm',
             'fixed_x_stiction_idealization','error']
    with (out/'v15_pattern_equilibria.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=columns,extrasaction='ignore');w.writeheader();w.writerows(rows)
    with (out/'v15_node_geometry.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['pattern','seed','node_index','x_mm','z_mm']);w.writerows(geometry)
    fig,axes=plt.subplots(1,2,figsize=(11.8,4.5))
    for r,q,model in best:
        nodes=model.configuration(q)[0]*1e3
        axes[0].plot(nodes[:,0],nodes[:,1],'o-',markersize=3,label=r['pattern'])
        axes[1].plot(np.arange(model.p.n),np.rad2deg(q[2:]),'o-',markersize=2,label=r['pattern'])
    axes[0].axhline(0,c='k',lw=1);axes[0].set_aspect('equal',adjustable='datalim')
    axes[0].set(xlabel='x [mm]',ylabel='z [mm]',title='Lowest-energy accepted equilibria among sampled seeds')
    axes[1].set(xlabel='Segment index',ylabel='Segment orientation [deg]',title='Local orientation of the 12 segments')
    for ax in axes: ax.grid(alpha=.25);ax.legend(fontsize=7)
    fig.tight_layout();fig.savefig(figures/'v15_magnetization_patterns.png',dpi=170);plt.close(fig)
    summary={'version':'1.5','purpose':'candidate magnetic-programming equilibrium screen',
             'tested_patterns':list(patterns),'n_segments':12,'candidate_runs':len(rows),
             'accepted_stationary_count':sum(r.get('accepted_stationary',False) for r in rows),
             'best_by_pattern':[r for r,_,_ in best],
             'paper_magnetization':'m(s)=m[cos(2pi*s/L+beta_R),sin(2pi*s/L+beta_R)] in material coordinates; beta_R=45 degrees by default, -90 degrees straight jump',
             'traversal_demonstrated':False,'takeoff_demonstrated':False,
             'notes':['Lowest-energy among tested local minima is NOT global equilibrium proof',
                      'Pattern values are design hypotheses; actual robot magnetic programming not characterized',
                      'Paper used external electromagnets and specified field waveforms; current device uses slower rotating permanent magnet',
                      'Grounded solver fixes node0 x and checks only a global friction bound; no local friction complementarity',
                      'Penalty contact, finite-thickness and material parameters are assumed; not experimental calibration',
                      'Passing static force residual does not guarantee dynamic stability',
                      'No self-contact or finite-strain material-law certification; the maximum strain proxy may invalidate small-strain bending assumptions']}
    (out/'v15_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print('SUMMARY',json.dumps({k:v for k,v in summary.items() if k not in ('best_by_pattern','notes')},indent=2))
    return summary

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',default='04_Obstacle_Traversal/results/v15_patterns')
    ap.add_argument('--figures',default='04_Obstacle_Traversal/figures/v15_patterns')
    ap.add_argument('--maxiter',type=int,default=1600)
    ap.add_argument('--seed-limit',type=int,default=4)
    ap.add_argument('--patterns',nargs='+',default=list(PATTERNS),choices=PATTERNS)
    a=ap.parse_args();screen(a.out,a.figures,a.patterns,a.maxiter,a.seed_limit)
