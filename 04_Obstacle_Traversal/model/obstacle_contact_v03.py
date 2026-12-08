#!/usr/bin/env python3
"""ME696 obstacle-aware constrained pose study v0.3.

Retains original 12-segment magnetoelastic energy, uses the baseline's
prescribed ground anchor per frame, and adds nonpenetration against a 2D step.
This is NOT a coupled rolling/contact-transfer solver; crossing is never
certified by this script. No source files in 02_Modeling are modified.
"""
import argparse
import csv
import json
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.optimize import minimize


def baseline_geometry(row, n=12):
    nodes = np.array([[float(row[f'x{j}_mm']), float(row[f'z{j}_mm'])] for j in range(n + 1)]) * 1e-3
    theta = np.unwrap(np.arctan2(np.diff(nodes[:, 1]), np.diff(nodes[:, 0])))
    return nodes, theta


def samples(nodes, subdivisions=4):
    """Points on each straight segment, includes endpoints."""
    f = np.linspace(0, 1, subdivisions + 1)
    return (nodes[:-1, None, :] * (1 - f[None, :, None]) +
            nodes[1:, None, :] * f[None, :, None]).reshape(-1, 2)


def signed_distance_box(points, left, right, top):
    """Exact point signed distance to x=[left,right], z=[0,top] rectangle.

    Negative if inside; positive outside; zero on boundary. Circular thickness
    proxy adds a clearance radius (NOT true strip finite-width mechanics).
    """
    center = np.array([(left + right) / 2, top / 2])
    half = np.array([(right - left) / 2, top / 2])
    q = np.abs(points - center) - half
    outside = np.linalg.norm(np.maximum(q, 0), axis=-1)
    inside = np.minimum(np.maximum(q[..., 0], q[..., 1]), 0)
    return outside + inside


def audit(nodes, params, left, right, height, subdivisions):
    pts = samples(nodes, subdivisions)
    radius = params.thickness_m / 2
    floor_gap = float(np.min(pts[:, 1] - radius))
    box_gap = float(np.min(signed_distance_box(pts, left, right, height) - radius))
    return floor_gap, box_gap


def solve_fixed_anchor(row, params, left, right, height, subdivisions, maxiter):
    from contact_equilibrium_v08 import anchored_nodes, total_energy, ENERGY_SCALE
    _, seed = baseline_geometry(row, params.segments)
    anchor = int(float(row['anchor']))
    anchor_x = float(row['anchor_x_mm']) * 1e-3

    def geom(th):
        return anchored_nodes(th, params, anchor, anchor_x)[0]

    def constraint(th):
        pts = samples(geom(th), subdivisions)
        radius = params.thickness_m / 2
        # Constraints scaled to millimeters for SLSQP.
        floor = (pts[:, 1] - radius) * 1e3
        box = (signed_distance_box(pts, left, right, height) - radius) * 1e3
        return np.r_[floor, box]

    def objective(th):
        return float(ENERGY_SCALE * total_energy(th, params, geom(th), density=1800.))

    trials = []
    for perturb in (0., 0.015, -0.015):
        res = minimize(objective, seed + perturb, method='SLSQP',
                       constraints=[{'type':'ineq', 'fun':constraint}],
                       options={'maxiter':maxiter, 'ftol':1e-9, 'disp':False})
        nd = geom(res.x)
        fg, bg = audit(nd, params, left, right, height, subdivisions)
        valid = bool(res.success and fg >= -5e-8 and bg >= -5e-8)
        trials.append((valid, res.fun, res, nd, fg, bg))
    valid, _, res, nodes, floor_gap, box_gap = min(trials, key=lambda a: (not a[0], a[1]))
    return dict(valid=bool(valid), success=bool(res.success), message=str(res.message),
                nodes=nodes, floor_gap_mm=floor_gap*1e3, obstacle_gap_mm=box_gap*1e3,
                energy_j=float(objective(res.x)/ENERGY_SCALE),
                angle_deg=float(row['angle_deg']), anchor=anchor, anchor_x_mm=anchor_x*1e3,
                baseline_inside=bool(audit(baseline_geometry(row, params.segments)[0], params,
                                           left, right, height, subdivisions)[1] < -5e-8))


def plot_results(results, left, right, height, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 5.5))
    ax.add_patch(plt.Rectangle((left*1e3, 0), (right-left)*1e3, height*1e3,
                               fc='#b27c5f', alpha=0.45, ec='#955539', lw=2,
                               label=f'Step: {height*1e3:.3f} mm'))
    for record in results:
        if not record['valid']:
            continue
        nd = record['nodes']*1e3
        ax.plot(nd[:,0],nd[:,1],'-o',lw=1.4,ms=2.2,label=f"{record['angle_deg']:g}° (fixed anchor)")
    ax.axhline(0,c='black',lw=1.2)
    ax.set(xlabel='Global X (mm)',ylabel='Height Z (mm)',
           title='Obstacle-aware fixed-anchor equilibria (NOT a traversal trajectory)')
    ax.set_aspect('equal',adjustable='datalim');ax.grid(alpha=.22)
    ax.legend(fontsize=8,loc='upper left',ncol=2);fig.tight_layout()
    fig.savefig(output,dpi=180);plt.close(fig)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--baseline',required=True,type=Path)
    ap.add_argument('--model-dir',required=True,type=Path)
    ap.add_argument('--out',required=True,type=Path)
    ap.add_argument('--figures',required=True,type=Path)
    ap.add_argument('--angles',nargs='+',type=float,default=[160,170,180,190,200,220,260,296,320])
    ap.add_argument('--step-left-mm',type=float,default=2.)
    ap.add_argument('--step-width-mm',type=float,default=.35)
    ap.add_argument('--height-mm',type=float,default=1.85)
    ap.add_argument('--subdivisions',type=int,default=4)
    ap.add_argument('--maxiter',type=int,default=800)
    args=ap.parse_args()
    if args.step_width_mm <= 0 or args.height_mm <= 0 or args.subdivisions < 1:
        ap.error('step width, height, subdivisions must be positive')
    sys.path.insert(0,str(args.model_dir.resolve()))
    from magnetic_strip import Parameters
    p=replace(Parameters(segments=12), young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
    required=10*p.thickness_m*1e3
    if args.height_mm+1e-9 < required: ap.error(f'Rubric requires height >= {required:.3f} mm')
    with args.baseline.open(newline='') as f:
        rows=list(csv.DictReader(f))
    if not rows: raise SystemExit('Baseline geometry CSV empty')
    left=args.step_left_mm*1e-3
    right=(args.step_left_mm+args.step_width_mm)*1e-3
    height=args.height_mm*1e-3
    chosen=[]
    for ang in args.angles:
        r=min(rows,key=lambda r:abs(float(r['angle_deg'])-ang))
        if abs(float(r['angle_deg'])-ang)>0.01:
            print(f'SKIP angle {ang}: no corresponding state in baseline');continue
        result=solve_fixed_anchor(r,p,left,right,height,args.subdivisions,args.maxiter)
        chosen.append(result)
        print(f"angle={ang:g}° anchor={result['anchor']} x={result['anchor_x_mm']:.3f} "
              f"baseline_collision={result['baseline_inside']} "
              f"solve={result['success']} accepted={result['valid']} "
              f"floor_gap={result['floor_gap_mm']:.6f}mm "
              f"step_gap={result['obstacle_gap_mm']:.6f}mm")
    args.out.mkdir(parents=True,exist_ok=True)
    args.figures.mkdir(parents=True,exist_ok=True)
    csvfile=args.out/'v03_obstacle_equilibria.csv'
    fields=['angle_deg','anchor','anchor_x_mm','baseline_inside','success','valid',
            'floor_gap_mm','obstacle_gap_mm','energy_j','message']
    with csvfile.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
        for r in chosen:w.writerow({k:r[k] for k in fields})
    summary=dict(model='v0.3 obstacle-aware constrained FIXED-ANCHOR local equilibrium',
                 baseline=str(args.baseline),step_left_mm=args.step_left_mm,
                 step_width_mm=args.step_width_mm,step_height_mm=args.height_mm,
                 minimum_rubric_height_mm=required,contact_proxy='sampled centerline circular radius t/2',
                 total_cases=len(chosen),accepted_cases=sum(r['valid'] for r in chosen),
                 failed_cases=sum(not r['valid'] for r in chosen),
                 complete_traversal=False,friction_and_contact_transfer_solved=False,
                 limitations=['fixed baseline anchors can force an impossible floor contact inside the step',
                              'independent local poses do not form a continuous trajectory',
                              'no vertical-wall friction or Coulomb force certification',
                              'segment sampling may miss collision between samples',
                              'circular thickness proxy is not exact finite-thickness strip contact',
                              'optimization failure does not prove physical impossibility'])
    (args.out/'v03_obstacle_summary.json').write_text(json.dumps(summary,indent=2))
    figfile=args.figures/'v03_obstacle_local_poses.png'
    plot_results(chosen,left,right,height,figfile)
    print('SUMMARY',json.dumps(summary,indent=2))
    print('SAVED:',csvfile,figfile)

if __name__=='__main__':main()
