"""ME696 v0.24: read-only prescribed-mode locomotion and force-fit audit.

Reads v21 centerline geometry; never reruns physical trajectory, and NEVER
certifies rolling/sliding. Changes to mu alter force fitting only, not shape.
"""
from __future__ import annotations
import argparse,csv,collections,math,sys
from dataclasses import replace
from pathlib import Path
import numpy as np
from magnetic_strip import Parameters
from multicontact_friction_v11 import cone_audit
from node0_release_v16 import signed_sliding

def truth(v): return str(v).lower() in ('true','1','yes')
def write(path,rows):
    if not rows:return
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--input',default='results/v21_full_cycle_geometry.csv')
    ap.add_argument('--output-dir',default='results/v24_friction')
    ap.add_argument('--mu',type=float,default=.35)
    ap.add_argument('--mu-grid',nargs='+',type=float,default=[.25,.35,.45,.60])
    ap.add_argument('--density',type=float,default=1800.)
    ap.add_argument('--contact-tol-um',type=float,default=.25)
    ap.add_argument('--residual-tol',type=float,default=.01)
    args=ap.parse_args()
    if args.mu<=0 or args.density<=0 or any(m<=0 for m in args.mu_grid):ap.error('mu and density must be >0')
    raw=list(csv.DictReader(open(args.input,newline='')))
    if len(raw)<2:raise RuntimeError('Input needs >=2 states')
    if not all(truth(r['accepted']) for r in raw):raise RuntimeError('Input contains rejected states; filter first')
    angle=np.array([float(r['angle_deg']) for r in raw]);
    if any(np.diff(angle)<=0):raise RuntimeError('Nonincreasing angles; input must be accepted ordered trajectory')
    n=12; all_nodes=np.array([[[float(r[f'x{j}_mm']),float(r[f'z{j}_mm'])] for j in range(n+1)] for r in raw])*1e-3
    com=np.array([float(r['com_x_mm']) for r in raw]);
    reconstructed=(all_nodes[:,:-1]+all_nodes[:,1:]).mean(axis=1)/2*1e3
    if np.max(abs(com-reconstructed[:,0]))>1e-6:raise RuntimeError('COM coordinates inconsistent with nodes')
    anchors=[int(r['anchor']) for r in raw];phases=[r['phase'] for r in raw]
    p0=replace(Parameters(segments=n),young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
    # Kinematics: all finite-difference velocities are changes per magnet degree,
    # not physical velocities: magnet angular speed is unspecified.
    motion=[];groups=collections.defaultdict(lambda:dict(dx=0.,abs_dx=0.,steps=0,angles=0.))
    max_fixed=0.;slip_dx=[];large_fixed=[]
    for i in range(1,len(raw)):
        a,b=anchors[i-1],anchors[i];prev,cur=all_nodes[i-1],all_nodes[i]
        dxcom=(cur[:-1,0].mean()+cur[1:,0].mean()-prev[:-1,0].mean()-prev[1:,0].mean())*500
        # above computes mean midpoint displacement in mm from meters
        if not np.isclose(dxcom,com[i]-com[i-1],atol=1e-9):raise RuntimeError('COM-delta calculation mismatch')
        is_slip=('sliding' in phases[i] and 'sliding' in phases[i-1])
        is_event=('transfer' in phases[i] or phases[i] in ('post_event','node0_release'))
        if is_slip:label='prescribed_node0_sliding'
        elif is_event or a!=b:label='support_transitions'
        else:label='fixed_anchor_equilibria'
        node0_dx=(cur[0,0]-prev[0,0])*1e6
        anchor_dx=(cur[b,0]-prev[b,0])*1e6
        if a==b and not is_slip:
            max_fixed=max(max_fixed,abs(anchor_dx))
            if abs(anchor_dx)>0.5:large_fixed.append((angle[i],b,anchor_dx))
        if is_slip:slip_dx.append(node0_dx)
        g=groups[label];g['dx']+=dxcom;g['abs_dx']+=abs(dxcom);g['steps']+=1;g['angles']+=angle[i]-angle[i-1]
        motion.append(dict(angle_start_deg=angle[i-1],angle_end_deg=angle[i],phase_start=phases[i-1],phase_end=phases[i],category=label,
                          anchor_start=a,anchor_end=b,delta_com_x_mm=dxcom,node0_delta_x_um=node0_dx,
                          end_anchor_delta_x_um=anchor_dx,angle_increment_deg=angle[i]-angle[i-1]))
    # One subtlety: the endpoint delta across sliding->release/branch edges is
    # classified as a transition, not purely sliding. Explicitly report that convention.
    forces=[];grid=[]
    for i,r in enumerate(raw):
        p=replace(p0,magnet_angle_rad=np.deg2rad(angle[i]));nodes=all_nodes[i]
        vec=np.diff(nodes,axis=0)
        theta=np.unwrap(np.arctan2(vec[:,1],vec[:,0])); anchor=anchors[i]
        gaps=(nodes[:,1]-p.thickness_m/2)*1e6
        near=[int(j) for j in np.where(gaps<=args.contact_tol_um)[0]]
        cc=cone_audit(theta,nodes,p,anchor,args.density,args.mu,args.contact_tol_um)
        N,T=cc['forces'].get(anchor,(0.,0.))
        row=dict(angle_deg=angle[i],phase=phases[i],anchor=anchor,contact_nodes=';'.join(map(str,near)),
                 cone_residual=cc['residual'],anchor_normal_uN=N*1e6,anchor_tangent_uN=T*1e6,
                 anchor_friction_utilization=(abs(T)/(args.mu*N) if N>1e-15 else float('nan')),
                 cone_pass=bool(cc['residual']<=args.residual_tol and N>0),
                 signed_sliding_normal0_uN='',signed_sliding_normal12_uN='',signed_sliding_tangent12_uN='',
                 signed_sliding_residual='',sliding_contact0_positive='',stick12_coulomb_pass='',
                 kinetic_law_check='',is_physics_certified=False)
        if 'sliding' in phases[i]:
            q=np.r_[theta,nodes[0,0]/p.length_m]
            signed,sres=signed_sliding(q,p,args.density,args.mu,-1)
            n0,n12,t12=map(float,signed)
            row.update(signed_sliding_normal0_uN=n0*1e6,signed_sliding_normal12_uN=n12*1e6,
                       signed_sliding_tangent12_uN=t12*1e6,signed_sliding_residual=sres,
                       sliding_contact0_positive=bool(n0>0),stick12_coulomb_pass=bool(n12>0 and abs(t12)<=args.mu*n12+1e-12),
                       kinetic_law_check='assumed T0=+mu*N0; slip direction must be checked from geometry')
        forces.append(row)
        for mu in args.mu_grid:
            audit=cone_audit(theta,nodes,p,anchor,args.density,mu,args.contact_tol_um)
            grid.append(dict(angle_deg=angle[i],phase=phases[i],anchor=anchor,mu=mu,
                             cone_residual=audit['residual'],cone_pass=audit['residual']<=args.residual_tol,
                             note='force refit on SAME prescribed geometry; NOT re-solved trajectory'))
    # Adjacent sampling can conceal rapid motion; this gives a kinematic screen only.
    out=Path(args.output_dir);out.mkdir(parents=True,exist_ok=True)
    write(out/'v24_motion_intervals.csv',motion)
    write(out/'v24_force_audit.csv',forces)
    write(out/'v24_mu_refit.csv',grid)
    print('=== v0.24 READ-ONLY FRICTION / LOCOMOTION AUDIT ===')
    print(f'States: {len(raw)}  angle: {angle[0]:.6f}–{angle[-1]:.6f}°  baseline mu={args.mu}')
    print(f'COM net X: {com[-1]-com[0]:+.6f} mm')
    print('DISPLACEMENT ATTRIBUTION (classified by destination state):')
    for key in ('fixed_anchor_equilibria','prescribed_node0_sliding','support_transitions'):
        g=groups[key];print(f'  {key:30s} signed_dx={g["dx"]:+.6f} mm abs_dx={g["abs_dx"]:.6f} mm steps={g["steps"]}')
    print(f'  attribution sum = {sum(g["dx"] for g in groups.values()):+.6f} mm')
    print(f'Fixed-anchor maximum X-change at same anchor (non-sliding states): {max_fixed:.5g} µm')
    print('Fixed anchor changes >0.5 µm:',len(large_fixed),large_fixed[:6])
    print('Sliding within-branch node0-X increments: count=',len(slip_dx),'min=',min(slip_dx) if slip_dx else None,'max=',max(slip_dx) if slip_dx else None,
          'all_negative=',all(v<0 for v in slip_dx))
    slide=[f for f in forces if 'sliding' in f['phase']]
    print('Sliding signed-force rows:',len(slide), 'signed residual max=',max((f['signed_sliding_residual'] for f in slide),default=float('nan')))
    print('Sliding node0 positive signed normals:',sum(bool(f['sliding_contact0_positive']) for f in slide),'/',len(slide))
    print('Sliding node12 sticking-cone feasible:',sum(bool(f['stick12_coulomb_pass']) for f in slide),'/',len(slide))
    print('Baseline cone fit passes:',sum(f['cone_pass'] for f in forces),'/',len(forces),'max residual=',max(f['cone_residual'] for f in forces))
    for mu in args.mu_grid:
        arr=[g for g in grid if g['mu']==mu]
        print(f'  mu={mu:g}: force-refit pass {sum(t["cone_pass"] for t in arr)}/{len(arr)}; not full sensitivity')
    print('LIMITATIONS: forces post-fit only; no coupled dynamics, no work/dissipation balance, no full-cycle parameter re-solves.')
    print('WARNING: fixed anchor does not imply no COM translation; deformation changes COM with anchor held fixed.')
    print('WARNING: motion attribution depends on interval classification; sliding/transition edge contributions are separated.')
    print('SAVED:',out)
if __name__=='__main__':main()
