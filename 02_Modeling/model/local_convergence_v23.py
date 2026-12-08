"""v0.23: TRUE local re-solves near 262 degrees, not a full rolling/mesh convergence proof.
Uses fixed support material station ~1/12 of arc length, prescribed world X,
and v0.8 constrained energy minimization. Separates mesh and parameter tests.
"""
from __future__ import annotations
import argparse,csv,sys
from dataclasses import replace
from pathlib import Path
import numpy as np
from magnetic_strip import Parameters
from contact_equilibrium_v08 import solve_angle, anchored_nodes, total_energy

sys.path.insert(0,str(Path(__file__).resolve().parent))

def load(path):
    with open(path,newline='') as f: rows=list(csv.DictReader(f))
    return [r for r in rows if r.get('accepted','').lower() in ('true','1')]

def reference(rows,ang):
    return min(rows,key=lambda r:abs(float(r['angle_deg'])-ang))

def sample_segment_angles(ref,n):
    x=np.array([float(ref[f'x{i}_mm']) for i in range(13)])
    z=np.array([float(ref[f'z{i}_mm']) for i in range(13)])
    theta=np.unwrap(np.arctan2(np.diff(z),np.diff(x)))
    sref=(np.arange(12)+.5)/12
    sn=(np.arange(n)+.5)/n
    return np.interp(sn,sref,theta,left=theta[0],right=theta[-1])

def com(nodes):return np.mean((nodes[:-1]+nodes[1:])/2,axis=0)

def polyline_sample(nodes,frac):
    s=np.linspace(0,1,len(nodes));return np.column_stack([np.interp(frac,s,nodes[:,i]) for i in (0,1)])

def clearance_arclength(nodes, min_frac=3/12):
    # Index-independent conservative nonlocal screen; still not full thick-shell collision.
    def pd(p,a,b):
        u=b-a; t=np.clip(np.dot(p-a,u)/max(np.dot(u,u),1e-30),0.,1.)
        return float(np.linalg.norm(p-a-t*u))
    best=(float('inf'),None,None)
    n=len(nodes)-1
    for i in range(n):
        for j in range(i+1,n):
            # mimic v0.22 segment-index diff >= 3 at 12 segments using fraction
            if (j-i)/n < min_frac-1e-10: continue
            a,b,c,d=nodes[i],nodes[i+1],nodes[j],nodes[j+1]
            dist=min(pd(a,c,d),pd(b,c,d),pd(c,a,b),pd(d,a,b))
            if dist<best[0]:best=(dist,i,j)
    return best

def writer(path,data):
    with open(path,'w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader();w.writerows(data)

def main():
    pa=argparse.ArgumentParser(description=__doc__)
    pa.add_argument('--input',default='results/v21_full_cycle_geometry.csv')
    pa.add_argument('--output-dir',default='results/v23')
    pa.add_argument('--meshes',type=int,nargs='+',default=[12,24])
    pa.add_argument('--angles',type=float,nargs='+',default=[260,262,264])
    pa.add_argument('--maxiter',type=int,default=1500)
    a=pa.parse_args()
    if any(n<4 for n in a.meshes):pa.error('All segment counts must be >=4')
    refs=load(a.input);out=Path(a.output_dir);out.mkdir(parents=True,exist_ok=True)
    base=Parameters(segments=12)
    base=replace(base,young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
    data=[]
    print('=== v0.23 LOCAL CONSTRAINED EQUILIBRIUM RE-SOLVES ===',flush=True)
    for angle in a.angles:
        rr=reference(refs,angle);actual=float(rr['angle_deg'])
        if abs(actual-angle)>1e-6:raise ValueError(f'No exact baseline state at {angle}; closest {actual}')
        fixed_x=float(rr['anchor_x_mm'])*1e-3
        pa0=replace(base,magnet_angle_rad=np.deg2rad(angle))
        # reference COM and geometry for corresponding material coordinates
        ref_nodes=np.array([[float(rr[f'x{i}_mm']),float(rr[f'z{i}_mm'])] for i in range(13)])*1e-3
        comp_ref=com(ref_nodes)
        print(f'Angle {angle:g}°, fixed support material fraction 1/12, x={fixed_x*1e3:.6f} mm',flush=True)
        for n in a.meshes:
            if n<8:raise ValueError('mesh should include >=8 segments for this benchmark')
            if n%12 != 0: print(f'  WARNING mesh {n}: anchored material location differs; not mesh convergence!',flush=True)
            # A fixed material-station anchor cannot be represented exactly except when n/12 integer.
            # Pin nearest mesh node to the ORIGINAL baseline station; this is a contact-index perturbation.
            anch=round(n/12)
            p=replace(pa0,segments=n)
            guess=sample_segment_angles(rr,n)
            res,nodes,_,_,gap=solve_angle(p,guess,anch,fixed_x,1800.,a.maxiter)
            disp=com(nodes)-comp_ref
            pts=polyline_sample(nodes,np.linspace(0,1,101))
            pts0=polyline_sample(ref_nodes,np.linspace(0,1,101))
            shape_rms=float(np.sqrt(np.mean(np.sum((pts-pts0)**2,axis=1))))
            clear,i,j=clearance_arclength(nodes)
            good=bool(res.success and gap>=-.05)
            line=dict(test='mesh_local',angle_deg=angle,segments=n,anchor_node=anch,
                actual_support_fraction=anch/n,target_support_fraction=1/12,
                young_pa=p.young_pa,magnetization_a_m=p.magnetization_a_m,
                solver_success=res.success,admissible_floor=good,min_gap_um=gap,
                com_x_mm=com(nodes)[0]*1e3,com_delta_x_vs_reference_um=disp[0]*1e6,
                shape_rms_vs_reference_um=shape_rms*1e6,
                minimum_nonlocal_clearance_um=clear*1e6,closest_pair=f'{i}-{j}',
                total_energy_nJ=total_energy(res.x,p,nodes,1800.)*1e9,
                full_cycle_recomputed=False)
            data.append(line)
            print(f'  mesh {n:2d}: solved={res.success} gap={gap:+.3g}µm COMdiff={disp[0]*1e6:+.2f}µm clearance={clear*1e6:.3f}µm',flush=True)
        # Material/field strength local re-solves on same mesh and same fixed support.
        for key,scale in [('young_pa',.9),('young_pa',1.1),('magnetization_a_m',.9),('magnetization_a_m',1.1)]:
            p=replace(pa0,**{key:getattr(pa0,key)*scale})
            guess=sample_segment_angles(rr,12)
            anch=int(rr['anchor'])
            # Keep same material anchor as baseline, not fixed 1/12 for parameter tests.
            anchor_x=float(ref_nodes[anch,0])
            result,nodes,_,_,gap=solve_angle(p,guess,anch,anchor_x,1800.,a.maxiter)
            disp=com(nodes)-comp_ref
            clear,i,j=clearance_arclength(nodes)
            pts=polyline_sample(nodes,np.linspace(0,1,101));pts0=polyline_sample(ref_nodes,np.linspace(0,1,101))
            data.append(dict(test='parameter_local_'+key,angle_deg=angle,segments=12,anchor_node=anch,
                actual_support_fraction=anch/12,target_support_fraction=anch/12,
                young_pa=p.young_pa,magnetization_a_m=p.magnetization_a_m,
                solver_success=result.success,admissible_floor=bool(result.success and gap>=-.05),min_gap_um=gap,
                com_x_mm=com(nodes)[0]*1e3,com_delta_x_vs_reference_um=disp[0]*1e6,
                shape_rms_vs_reference_um=float(np.sqrt(np.mean(np.sum((pts-pts0)**2,axis=1))))*1e6,
                minimum_nonlocal_clearance_um=clear*1e6,closest_pair=f'{i}-{j}',
                total_energy_nJ=total_energy(result.x,p,nodes,1800.)*1e9,
                full_cycle_recomputed=False))
            print(f'  {key} {scale:.1f}×: solved={result.success} COMdiff={disp[0]*1e6:+.2f}µm clearance={clear*1e6:.3f}µm',flush=True)
    path=out/'v23_local_resolves.csv';writer(path,data)
    print('SAVED:',path)
    print('LIMITATIONS: local re-solves only; nonmultiples of 12 change the material support station; not full-cycle mesh or parameter convergence.')

if __name__=='__main__':main()
