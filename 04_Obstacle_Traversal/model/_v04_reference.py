#!/usr/bin/env python3
"""ME696 v0.4: candidate contact support search + audited sequential continuation.

Separate from the verified v0.24 flat-ground model and v0.3 obstacle pose screen.
Tests lower-floor / near-wall / step-top support anchors. Solves constrained
quasi-static equilibria with the original energy functional. Local poses do
NOT prove frictional transfer or passage. The continuity gate is conservative.
"""
import argparse, csv, json, sys
from dataclasses import replace
from pathlib import Path
import numpy as np
from scipy.optimize import minimize


def baseline(row, n):
    nd=np.array([[float(row[f'x{i}_mm']),float(row[f'z{i}_mm'])] for i in range(n+1)])*1e-3
    th=np.unwrap(np.arctan2(np.diff(nd[:,1]),np.diff(nd[:,0])))
    return nd,th


def geom_at(theta,p,anchor,point):
    from contact_equilibrium_v08 import world_nodes
    raw=world_nodes(theta,p,0.,0.)
    return raw + (np.asarray(point)-raw[anchor])


def sample_segments(nd,nsub):
    v=np.linspace(0.,1.,nsub+1)
    return (nd[:-1,None,:]*(1.-v[None,:,None])+nd[1:,None,:]*v[None,:,None]).reshape(-1,2)


def box_sd(pts,left,right,height):
    mid=np.array([(left+right)/2,height/2]); half=np.array([(right-left)/2,height/2])
    q=np.abs(pts-mid)-half
    return np.linalg.norm(np.maximum(q,0),axis=-1)+np.minimum(np.maximum(q[...,0],q[...,1]),0)


def gaps(nd,p,left,right,height,nsub):
    pts=sample_segments(nd,nsub);r=p.thickness_m/2
    return float(np.min(pts[:,1]-r)),float(np.min(box_sd(pts,left,right,height)-r))


def supports_from_seed(row,nd,p,left,right,height,prev,limit=12):
    """Anchor candidates tied to near-baseline nodes or prior active support.

    Support locations are *candidate prescribed positions*, not dynamically
    selected by a complementarity law. Wall candidates only considered where
    their node is near the wall. No fictitious teleporting anchors are added.
    """
    r=p.thickness_m/2; n=p.segments
    base=int(float(row['anchor']))
    indices={base,*range(max(0,base-2),min(n,base+2)+1)}
    if prev is not None:
        indices.update(range(max(0,prev['anchor']-1),min(n,prev['anchor']+1)+1))
    choices=[]
    for j in sorted(indices):
        x=float(nd[j,0]);z=float(nd[j,1]);
        if prev is not None:
            # The previous pose is the preferred source of physical support candidates.
            x=float(prev['nodes'][j,0]);z=float(prev['nodes'][j,1])
        if x<=left-r or x>=right+r:
            choices.append((j,'floor',(x,r)))
        if left-1.5e-3<=x<=right+1.5e-3:
            xc=float(np.clip(x,left+r,right-r))
            choices.append((j,'top',(xc,height+r)))
            # A vertical-wall contact is parameterized by a chosen z station.
            # Prefer the height of the corresponding node, clamped to wall span.
            if z < height+r:
                zw=float(np.clip(z,r,height-r))
                choices.append((j,'left_wall',(left-r,zw)))
                choices.append((j,'right_wall',(right+r,zw)))
    if prev is not None:
        choices.insert(0,(prev['anchor'],prev['support'],tuple(prev['nodes'][prev['anchor']])))
    # prioritize modes near source, then cap to avoid combinatorial solver explosion
    distinct=[]; seen=set()
    for c in choices:
        key=(c[0],c[1],round(c[2][0],8),round(c[2][1],8))
        if key not in seen:seen.add(key);distinct.append(c)
    return distinct[:limit]


def solve_candidate(row,p,anchor,mode,point,theta_seed,left,right,height,nsub,maxiter):
    from contact_equilibrium_v08 import total_energy,ENERGY_SCALE
    radius=p.thickness_m/2
    def coords(th):return geom_at(th,p,anchor,point)
    # Don't impose the exactly-zero contact itself as a redundant inequality.
    def con(th):
        nd=coords(th);pts=sample_segments(nd,nsub)
        fg=(pts[:,1]-radius)*1e3
        og=(box_sd(pts,left,right,height)-radius)*1e3
        return np.r_[fg,og]
    def fun(th):return float(ENERGY_SCALE*total_energy(th,p,coords(th),1800.))
    res=minimize(fun,theta_seed,method='SLSQP',constraints=[dict(type='ineq',fun=con)],
                 options=dict(maxiter=maxiter,ftol=2e-8,disp=False))
    nd=coords(res.x);fg,og=gaps(nd,p,left,right,height,nsub)
    accepted=bool(res.success and fg>=-2e-6 and og>=-2e-6)
    return dict(accepted=accepted,success=bool(res.success),anchor=anchor,support=mode,
                nodes=nd,theta=res.x,energy_scaled=float(res.fun),
                floor_gap_mm=fg*1e3,obstacle_gap_mm=og*1e3,
                message=str(res.message),support_x_mm=point[0]*1e3,support_z_mm=point[1]*1e3)


def serialize(path,rows):
    cols=['angle_deg','anchor','support','success','accepted','floor_gap_mm','obstacle_gap_mm',
          'support_x_mm','support_z_mm','energy_scaled','max_node_jump_mm','left_of_step','right_of_step','passed_continuity']
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=cols);w.writeheader()
        for r in rows:w.writerow({key:r.get(key,'') for key in cols})


def plot(rows,left,right,height,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(9,5.5));ax.add_patch(plt.Rectangle((left*1e3,0),(right-left)*1e3,height*1e3,facecolor='#bd9075',alpha=.6))
    for r in rows:
        if not r.get('accepted'):continue
        nd=r['nodes']*1e3
        ax.plot(nd[:,0],nd[:,1],'-o',ms=2,lw=1.2,label=f"{r['angle_deg']:g}° {r['support']}")
    ax.axhline(0,color='black',lw=1)
    ax.set(xlabel='Global X [mm]',ylabel='Z above floor [mm]',title='Candidate obstacle support equilibria (NOT certified traversal)')
    ax.set_aspect('equal',adjustable='datalim');ax.grid(alpha=.2);ax.legend(fontsize=7,ncol=2,loc='upper right')
    fig.tight_layout();fig.savefig(out,dpi=160);plt.close(fig)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--baseline',required=True,type=Path);ap.add_argument('--model-dir',required=True,type=Path)
    ap.add_argument('--out',required=True,type=Path);ap.add_argument('--figures',required=True,type=Path)
    ap.add_argument('--angles',nargs='+',type=float,default=[150,160,170,180,190,200,220,260,296,320])
    ap.add_argument('--step-left-mm',type=float,default=2.);ap.add_argument('--step-width-mm',type=float,default=.35)
    ap.add_argument('--height-mm',type=float,default=1.85);ap.add_argument('--subdivisions',type=int,default=4)
    ap.add_argument('--maxiter',type=int,default=250);ap.add_argument('--max-candidates',type=int,default=12)
    ap.add_argument('--max-step-jump-mm',type=float,default=.5)
    args=ap.parse_args();sys.path.insert(0,str(args.model_dir.resolve()))
    from magnetic_strip import Parameters
    if args.height_mm<1.85-1e-9 or args.step_width_mm<=0:ap.error('obstacle must satisfy h>=1.85 mm; width positive')
    p=replace(Parameters(segments=12),young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
    left=args.step_left_mm*1e-3;right=(args.step_left_mm+args.step_width_mm)*1e-3;height=args.height_mm*1e-3
    with args.baseline.open(newline='') as f:base_rows=list(csv.DictReader(f))
    output=[];prev=None;counts=[];continuous=True
    for ang in args.angles:
        matches=[r for r in base_rows if abs(float(r['angle_deg'])-ang)<.01]
        if not matches:print(f'SKIP {ang}: no baseline state');continuous=False;continue
        row=matches[0];base_nd,base_th=baseline(row,p.segments)
        seeds=[base_th] if prev is None else [prev['theta'],base_th]
        modes=supports_from_seed(row,base_nd,p,left,right,height,prev,args.max_candidates)
        candidates=[]
        pa=replace(p,magnet_angle_rad=np.deg2rad(ang))
        for anchor,mode,pt in modes:
            for seed in seeds:
                sol=solve_candidate(row,pa,anchor,mode,pt,seed,left,right,height,args.subdivisions,args.maxiter)
                if sol['accepted']:
                    sol['angle_deg']=ang
                    sol['max_node_jump_mm']=float(np.max(np.linalg.norm(sol['nodes']-(prev['nodes'] if prev else base_nd),axis=1))*1e3)
                    sol['passed_continuity']=(prev is None or sol['max_node_jump_mm']<=args.max_step_jump_mm)
                    sol['left_of_step']=bool(np.max(sol['nodes'][:,0])<left-p.thickness_m/2)
                    sol['right_of_step']=bool(np.min(sol['nodes'][:,0])>right+p.thickness_m/2)
                    candidates.append(sol)
        counts.append(dict(angle_deg=ang,candidate_modes=len(modes),accepted_candidates=len(candidates)))
        feasible=[s for s in candidates if s['passed_continuity']]
        if not feasible:
            continuous=False
            # Keep diagnostic first local pose if available, but do NOT seed continuation from it.
            diagnostic=min(candidates,key=lambda s:s['max_node_jump_mm']) if candidates else None
            print(f'angle={ang:g}° attempted={len(modes)} accepted={len(candidates)} continuity_pass=0 -> STOP')
            if diagnostic is not None:
                diagnostic['passed_continuity']=False;output.append(diagnostic)
            break
        best=min(feasible,key=lambda s:(s['max_node_jump_mm'],s['energy_scaled']))
        output.append(best);prev=best
        print(f"angle={ang:g}° tried={len(modes)} accepted={len(candidates)} support={best['support']} node={best['anchor']} "
              f"jump={best['max_node_jump_mm']:.4f}mm floor_gap={best['floor_gap_mm']:.5g}mm box_gap={best['obstacle_gap_mm']:.5g}mm")
    args.out.mkdir(parents=True,exist_ok=True);args.figures.mkdir(parents=True,exist_ok=True)
    serialize(args.out/'v04_support_path.csv',output)
    with (args.out/'v04_candidate_counts.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=['angle_deg','candidate_modes','accepted_candidates']);w.writeheader();w.writerows(counts)
    # Even when all angles pass, a finite angle grid does not certify continuous passage/contact forces.
    summary=dict(model='v0.4 local support-mode search with conservative pose-continuity gate',
                 n_requested=len(args.angles),n_processed=len(counts),n_retained=len(output),
                 total_accepted_local_candidates=sum(c['accepted_candidates'] for c in counts),
                 path_sampled_continuity=bool(continuous and len(output)==len(args.angles)),
                 physical_contact_transfer_certified=False,complete_traversal=False,
                 height_mm=args.height_mm,required_height_mm=1.85,
                 constraints='discrete sampled segment points; circular thickness proxy',
                 limitations=['support locations are candidate prescriptions, not derived from contact complementarity',
                              'static friction, reaction forces and mechanical work not certified',
                              'sampled-angle continuity does not exclude collisions between angles',
                              'no topological/path crossing unless demonstrated by entire-strip positions',
                              'fixed-rate rotation and drive physics are not modeled'])
    (args.out/'v04_summary.json').write_text(json.dumps(summary,indent=2))
    plot(output,left,right,height,args.figures/'v04_candidate_support_poses.png')
    print('SUMMARY',json.dumps(summary,indent=2));print('SAVED',args.out/'v04_summary.json')

if __name__=='__main__':main()
