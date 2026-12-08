#!/usr/bin/env python3
"""ME696 v0.5: adaptive angular continuation of obstacle-aware equilibria.

Uses v0.4's original magnetoelastic energy and nonpenetration constraints.
Support points remain prescribed candidates; does not certify contact forces,
friction, or complete traversal. Never accepts a discontinuous pose.
"""
import argparse
import csv
import json
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

# Import from the installed v0.4 module, do not modify v0.4.
from obstacle_support_transition_v04 import (
    baseline, supports_from_seed, solve_candidate, sample_segments, box_sd,
)


def interpolate_baseline(rows, angle, n):
    """Use angularly adjacent v0.21 states for seed geometry between samples.

    This is only a numerical seed. Physical state is solved separately.
    """
    angles = np.array([float(r['angle_deg']) for r in rows], dtype=float)
    ix = int(np.searchsorted(angles, angle))
    if ix == 0:
        r = dict(rows[0]); r['angle_deg'] = str(angle)
        nd, th = baseline(r, n)
        return r, nd, th
    if ix >= len(rows):
        r = dict(rows[-1]); r['angle_deg'] = str(angle)
        nd, th = baseline(r, n)
        return r, nd, th
    if abs(angles[ix] - angle) < 1e-8:
        r = dict(rows[ix]); nd, th = baseline(r, n)
        return r, nd, th
    low, high = rows[ix - 1], rows[ix]
    weight = (angle - angles[ix - 1]) / (angles[ix] - angles[ix - 1])
    nd0, th0 = baseline(low, n)
    nd1, th1 = baseline(high, n)
    nd = (1 - weight) * nd0 + weight * nd1
    # unwrap relative to the earlier baseline for consistent numerical initialization
    th = th0 + weight * (th1 + 2*np.pi*np.round((th0-th1)/(2*np.pi)) - th0)
    r = dict(low if weight < .5 else high)
    r['angle_deg'] = str(angle)
    return r, nd, th


def choose_pose(angle, base_rows, p, prev, left, right, height, args):
    row, nd, th = interpolate_baseline(base_rows, angle, p.segments)
    pp = replace(p, magnet_angle_rad=np.deg2rad(angle))
    modes = supports_from_seed(row, nd, pp, left, right, height, prev, limit=args.max_candidates)
    checked = 0
    accepted = 0
    closest = float('inf')
    best = None
    best_score = None
    failure_counts = {}
    for anchor, mode, point in modes:
        # Warm-start from previous valid equilibrium. Only try the baseline when
        # first solve fails, to avoid unnecessary cold-start solver calls.
        seeds = [prev['theta']] if prev is not None else [th]
        for seed in seeds:
            sol = solve_candidate(row, pp, anchor, mode, point, seed, left, right,
                                  height, args.subdivisions, args.maxiter)
            checked += 1
            if not sol['accepted']:
                k = str(sol['message'])[:80]
                failure_counts[k] = failure_counts.get(k, 0) + 1
                continue
            accepted += 1
            jump = float(np.max(np.linalg.norm(sol['nodes'] - (prev['nodes'] if prev else nd), axis=1)) * 1e3)
            closest = min(closest, jump)
            if prev is not None and jump > args.max_node_jump_mm + 1e-10:
                continue
            # Minimize pose jump, then retain support if close, then energy.
            score = (jump, int(prev is not None and (anchor, mode) != (prev['anchor'], prev['support'])), sol['energy_scaled'])
            if best is None or score < best_score:
                best, best_score = sol, score
                best['max_node_jump_mm'] = jump
    diagnostics = {'attempted_modes': len(modes), 'optimizer_calls': checked,
                   'accepted_local': accepted, 'nearest_jump_mm': None if np.isinf(closest) else closest,
                   'failure_messages': failure_counts}
    if best is not None:
        best['angle_deg'] = float(angle)
        best['passed_continuity'] = True
        best['left_of_step'] = bool(np.max(best['nodes'][:, 0]) < left - p.thickness_m/2)
        best['right_of_step'] = bool(np.min(best['nodes'][:, 0]) > right + p.thickness_m/2)
        best['max_height_mm'] = float(np.max(best['nodes'][:, 1]) * 1e3 + p.thickness_m * 500)
        best['front_mm'] = float(np.max(best['nodes'][:, 0]) * 1e3)
        best['rear_mm'] = float(np.min(best['nodes'][:, 0]) * 1e3)
        best['diagnostics'] = diagnostics
    return best, diagnostics


def save(path, entries, fields):
    with path.open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for row in entries:
            w.writerow({k: row.get(k, '') for k in fields})


def plot(path, valid, left, right, height):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9.5, 5.5))
    ax.add_patch(plt.Rectangle((left*1000, 0), (right-left)*1000, height*1000,
                               facecolor='#c79578', alpha=.6, label='1.85 mm obstacle'))
    if valid:
        stride = max(1, len(valid)//12)
        samples = valid[::stride]
        if samples[-1] is not valid[-1]:samples.append(valid[-1])
        for pose in samples:
            nd = pose['nodes']*1000
            ax.plot(nd[:,0], nd[:,1], '-o', lw=1.2, ms=2,
                    label=f"{pose['angle_deg']:.2f}° {pose['support']}")
    ax.axhline(0, color='black', lw=1)
    ax.set(xlabel='X (mm)',ylabel='Z (mm)',
           title='v0.5 Adaptive obstacle-contact continuation (NOT certified traversal)')
    ax.grid(alpha=.2);ax.set_aspect('equal', adjustable='datalim')
    ax.legend(fontsize=7,ncol=2,loc='best');fig.tight_layout();fig.savefig(path,dpi=170);plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--baseline', type=Path, required=True)
    ap.add_argument('--model-dir', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--figures', type=Path, required=True)
    ap.add_argument('--start-angle', type=float, default=150.)
    ap.add_argument('--end-angle', type=float, default=190.)
    ap.add_argument('--initial-step-deg', type=float, default=1.)
    ap.add_argument('--min-step-deg', type=float, default=.25)
    ap.add_argument('--step-left-mm', type=float, default=2.)
    ap.add_argument('--step-width-mm', type=float, default=.35)
    ap.add_argument('--height-mm', type=float, default=1.85)
    ap.add_argument('--max-node-jump-mm', type=float, default=.5)
    ap.add_argument('--maxiter', type=int, default=160)
    ap.add_argument('--max-candidates', type=int, default=8)
    ap.add_argument('--subdivisions', type=int, default=6)
    ap.add_argument('--max-total-attempts', type=int, default=250)
    args = ap.parse_args()
    if not args.baseline.is_file():ap.error(f'Baseline missing: {args.baseline}')
    if not args.model_dir.is_dir():ap.error(f'Model directory missing: {args.model_dir}')
    if args.height_mm < 1.85 or args.step_width_mm <= 0:ap.error('Required obstacle height >=1.85 mm and width>0')
    if args.end_angle <= args.start_angle or args.initial_step_deg <= 0 or args.min_step_deg <= 0:
        ap.error('Need end>start and positive step sizes')
    if args.min_step_deg > args.initial_step_deg:ap.error('min step must be <= initial step')
    sys.path.insert(0, str(args.model_dir.resolve()))
    from magnetic_strip import Parameters
    p = replace(Parameters(segments=12), young_pa=84500., magnetization_a_m=62000., magnet_z_m=-.04102)
    left, right, h = args.step_left_mm*.001, (args.step_left_mm+args.step_width_mm)*.001, args.height_mm*.001
    with args.baseline.open(newline='') as f: rows = list(csv.DictReader(f))
    if not rows:ap.error('Empty baseline')
    rows.sort(key=lambda r: float(r['angle_deg']))
    if args.start_angle < float(rows[0]['angle_deg']) or args.end_angle > float(rows[-1]['angle_deg']):
        ap.error('Angular window outside baseline CSV')
    out, figs = args.out, args.figures
    out.mkdir(parents=True,exist_ok=True);figs.mkdir(parents=True,exist_ok=True)
    prev = None
    current = args.start_angle
    step = args.initial_step_deg
    valid, attempts = [], []
    last_failure = None
    n_fail = 0
    for attempt_id in range(args.max_total_attempts):
        proposed = current if prev is None else min(args.end_angle, current+step)
        pose, diag = choose_pose(proposed, rows, p, prev, left, right, h, args)
        ok = pose is not None
        attempts.append({'attempt':attempt_id+1,'angle_deg':round(proposed,6), 'step_deg':0 if prev is None else step,
                         'accepted':int(ok),'attempted_modes':diag['attempted_modes'],
                         'optimizer_calls':diag['optimizer_calls'],'accepted_local':diag['accepted_local'],
                         'nearest_jump_mm':diag['nearest_jump_mm'],
                         'status': 'accepted' if ok else ('no_converged_continuous_pose')})
        if ok:
            prev = pose
            valid.append(pose)
            current = proposed
            print(f"PASS angle={current:.3f}° step={step:.3f}° support={pose['support']} node={pose['anchor']} "
                  f"jump={pose['max_node_jump_mm']:.4f}mm floor_gap={pose['floor_gap_mm']:.5g}mm box_gap={pose['obstacle_gap_mm']:.5g}mm")
            # Keep a conservative step size after recovery (never accelerate beyond initial step).
            step = min(args.initial_step_deg, step*1.5)
            if current >= args.end_angle - 1e-9:
                break
        else:
            n_fail += 1
            last_failure = {'angle_deg':proposed,'current_accepted_angle_deg':current if prev else None,
                            'nearest_jump_mm':diag['nearest_jump_mm'],
                            'accepted_local':diag['accepted_local'],
                            'solver_failures':diag['failure_messages']}
            next_step = step/2
            print(f"RETRY angle={proposed:.3f}° nearest_jump={diag['nearest_jump_mm']} "
                  f"local={diag['accepted_local']} reduce_step={next_step:.3f}°")
            if prev is None or next_step < args.min_step_deg - 1e-12:
                print('STOP: start pose unavailable or minimum angular step reached')
                break
            step = next_step
    else:
        last_failure = {'reason':'max_total_attempts','last_valid_angle_deg':current if prev else None}
    fields=['angle_deg','anchor','support','floor_gap_mm','obstacle_gap_mm','support_x_mm','support_z_mm',
            'max_node_jump_mm','max_height_mm','front_mm','rear_mm','left_of_step','right_of_step']
    save(out/'v05_accepted_path.csv', valid, fields)
    save(out/'v05_attempt_log.csv', attempts, ['attempt','angle_deg','step_deg','accepted','attempted_modes',
                                               'optimizer_calls','accepted_local','nearest_jump_mm','status'])
    # Preserve actual per-node geometry for inspecting support mode and nonpenetration.
    nodefields=['angle_deg','node','x_mm','z_mm','support','anchor']
    node_rows=[]
    for pose in valid:
        for j, xy in enumerate(pose['nodes']):
            node_rows.append({'angle_deg':pose['angle_deg'],'node':j,'x_mm':xy[0]*1000,
                              'z_mm':xy[1]*1000,'support':pose['support'],'anchor':pose['anchor']})
    save(out/'v05_node_geometry.csv', node_rows, nodefields)
    reached = bool(valid and valid[-1]['angle_deg'] >= args.end_angle-1e-9)
    crossings = any(pose['right_of_step'] for pose in valid)
    summary = {'model':'v0.5 adaptive warm-started local obstacle equilibria',
               'requested_angle_window_deg':[args.start_angle,args.end_angle],
               'last_accepted_angle_deg':valid[-1]['angle_deg'] if valid else None,
               'reached_requested_end_angle':reached,
               'number_accepted':len(valid),'number_attempts':len(attempts),'number_retries':n_fail,
               'maximum_accepted_node_jump_mm':max((s['max_node_jump_mm'] for s in valid),default=None),
               'last_failure':last_failure,'height_mm':args.height_mm,
               'any_fully_right_of_obstacle':crossings,
               'complete_traversal':False,
               'physical_contact_transfer_certified':False,
               'explanation':'Local constrained equilibria with prescribed supports; no complementarity/friction certification, continuous inter-angle collision check, or complete-crossing proof',
               'discretization_note':'Collision constraints sampled along centerline segments with circular thickness-radius approximation'}
    (out/'v05_summary.json').write_text(json.dumps(summary,indent=2))
    plot(figs/'v05_adaptive_path.png',valid,left,right,h)
    print('SUMMARY',json.dumps(summary,indent=2))
    print('SAVED',out/'v05_accepted_path.csv',out/'v05_attempt_log.csv',out/'v05_summary.json',figs/'v05_adaptive_path.png')


if __name__ == '__main__':
    main()
