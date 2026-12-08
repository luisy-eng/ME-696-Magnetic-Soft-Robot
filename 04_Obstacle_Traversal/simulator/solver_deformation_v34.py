#!/usr/bin/env python3
"""Calculate a new grounded static deformation with the existing v2.0 mechanics.
The first node's x-coordinate is fixed. This is not a rolling or phase-matched model.
"""
import argparse, json, math, sys
from dataclasses import replace
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'model'))
import numpy as np
from segmented_convergence_v20 import MeshStrip
from magnetization_patterns_v15 import initial_seeds


def run(a):
    m=MeshStrip(12)
    m.p=replace(m.p, density=1860., youngs_modulus=a.stiffness_kpa*1000)
    m.mp=replace(m.mp, magnet_center_z_m=-a.gap_mm/1000,
                 magnet_center_x_m=a.offset_mm/1000)
    m.material_angles=(2*np.pi*(np.arange(12)+.5)/12 if a.profile=='harmonic' else np.zeros(12))+np.deg2rad(a.phase_deg)
    field=np.deg2rad(a.angle_deg)
    candidates=[]
    seeds=initial_seeds(m)
    for name in ['horizontal','arc_+3','arc_-3']:
        # Names of the curved seeds depend on the original source formatting.
        if name not in seeds:
            continue
        seed=seeds[name].copy(); seed[0]=-m.p.length/2
        print('Testing equilibrium seed '+name,flush=True)
        try:
            q,d=m.equilibrate(seed,field=field,maxiter=350)
            nodes,centers,_,_=m.configuration(q)
            sc=m.self_contacts(q)
            residual=float(d['equilibrium_gradient_norm_scaled'])
            ground=float(d['max_penetration_mm']); overlap=float(sc['max_overlap_m']*1000)
            values=np.r_[q,residual,ground,overlap,d['energy_J']]
            if not np.all(np.isfinite(values)): continue
            accepted=residual<1e-4 and ground<.005 and overlap<.005
            candidates.append((not accepted,float(d['energy_J']),residual,q,d,sc,name))
        except (ValueError,RuntimeError,ArithmeticError,np.linalg.LinAlgError) as exc:
            print('Seed rejected: '+str(exc)[:200],flush=True)
    if not candidates: raise RuntimeError('No finite equilibrium candidate found for these inputs.')
    rejected,energy,residual,q,d,sc,name=min(candidates,key=lambda c:(c[0],c[1] if not c[0] else c[2]))
    nodes,centers,_,_=m.configuration(q)
    B,_=m.field_and_gradient(centers,field)
    out={'kind':'deformation','model':'v2.0 grounded equilibrium; dipole field; fixed first-node x',
         'params':{k:getattr(a,k) for k in ('angle_deg','gap_mm','offset_mm','phase_deg','profile','stiffness_kpa')},
         'nodes_mm':(nodes*1000).tolist(),'magnet_mm':[a.offset_mm,-a.gap_mm],
         'length_mm':m.p.length*1000,'width_mm':m.p.width*1000,'thickness_mm':m.p.thickness*1000,
         'tip_mm':(nodes[-1]*1000).tolist(),'com_mm':(centers.mean(0)*1000).tolist(),
         'height_mm':float((nodes[:,1].max()+m.p.radius)*1000),
         'end_to_end_mm':float(np.linalg.norm(nodes[-1]-nodes[0])*1000),
         'mean_field_mt':float(np.linalg.norm(B,axis=1).mean()*1000),
         'strain_proxy':float(m.p.radius*np.max(np.abs(np.diff(q[2:])))/m.p.link_length),
         'ground_penetration_mm':float(d['max_penetration_mm']),
         'self_overlap_mm':float(sc['max_overlap_m']*1000),'residual_scaled':residual,
         'friction_screen_pass':bool(d['required_stiction_within_bound']),
         'equilibrium_screen_pass':bool(not rejected), 'seed':name,'energy_J':energy,
         'limitations':['Fixed first-node horizontal coordinate; not free rolling.', 'Point-dipole approximation of cube; material and gap not calibrated.', 'Static candidate selected from three seeds; global minimum not established.', 'Nominal centered hardware setup; exact experimental magnet phase and shape not measured.']}
    Path(a.out).write_text(json.dumps(out,allow_nan=False,indent=2))
    print('Equilibrium screen '+('passed' if not rejected else 'NOT passed'),flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name,default in [('angle-deg',90.),('gap-mm',41.02),('offset-mm',0.),('phase-deg',45.),('stiffness-kpa',84.5)]:
        p.add_argument('--'+name,type=float,default=default)
    p.add_argument('--profile',choices=['harmonic','uniform'],default='harmonic')
    p.add_argument('--out',required=True)
    a=p.parse_args(); run(a)
