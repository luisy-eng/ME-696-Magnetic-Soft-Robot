"""ME696 v0.12: second (7 -> 6) contact-release/transfer candidate.

Continues the previously tested prescribed 8->7 branch and searches for a
SIGNED node-7 normal reaction crossing with node 6 as an additional contact.
No rolling, dynamics, calibrated friction, or proof of a physically reachable path.
Requires locally corrected contact_equilibrium_v08.py and v0.9/v0.11.
"""
from __future__ import annotations
import argparse
import csv
from dataclasses import replace
from pathlib import Path
import numpy as np
from magnetic_strip import Parameters
from contact_equilibrium_v08 import initial_configuration, solve_angle, anchored_nodes
from contact_transfer_v09 import signed_forces
from multicontact_friction_v11 import cone_audit


def evaluate(p, angle, seed, anchor, anchor_x, a):
    pa = replace(p, magnet_angle_rad=np.deg2rad(float(angle)))
    res, nodes, tx, tz, min_gap = solve_angle(pa, seed, anchor, anchor_x, a.density, a.maxiter)
    if not res.success or min_gap < -a.gap_tol_um:
        raise RuntimeError(f'Geometry solver failed at {angle:.8f} degrees: {res.message}, min gap={min_gap:.4g} um')
    gaps = (nodes[:,1] - pa.thickness_m/2)*1e6
    near = sorted(j for j in range(p.segments+1) if j != anchor and gaps[j] <= a.contact_tol_um)
    signed, signed_residual = signed_forces(res.x, nodes, pa, anchor, near, a.density)
    cone = cone_audit(res.x, nodes, pa, anchor, a.density, a.mu, a.contact_tol_um)
    return dict(angle=float(angle), theta=res.x.copy(), nodes=nodes, tx=float(tx), anchor=anchor,
                ax=float(anchor_x), gaps=gaps, near=near, signed=signed,
                signed_res=float(signed_residual), cone=cone)


def as_row(c, state, reset=float('nan'), relax=float('nan')):
    cone=c['cone']; forces=cone['forces']; n6,t6=forces.get(6,(0.,0.)); n7,t7=forces.get(7,(0.,0.))
    return dict(state=state, angle_deg=c['angle'], anchor=c['anchor'], anchor_world_x_mm=c['ax']*1e3,
                x_reference_mm=c['tx']*1e3, node6_gap_um=c['gaps'][6], node7_gap_um=c['gaps'][7],
                min_gap_um=float(np.min(c['gaps'])), near_contacts=';'.join(map(str,c['near'])),
                signed_anchor_normal_uN=c['signed'][1]*1e6, signed_fit_residual=c['signed_res'],
                cone_fit_residual=cone['residual'], n6_uN=n6*1e6, t6_uN=t6*1e6,
                n7_uN=n7*1e6, t7_uN=t7*1e6,
                instant_reset_um=reset, same_angle_re_equilibration_um=relax,
                physical_contact_certified=False, rolling_certified=False)


def save(rows, path):
    path.parent.mkdir(parents=True,exist_ok=True)
    if rows:
        with path.open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print('SAVED:',path)


def run(a):
    if a.segments != 12: raise ValueError('Reference experiment is restricted to 12 segments')
    if not (a.second_start_deg < a.end_deg and a.first_transfer_deg < a.second_start_deg):
        raise ValueError('Invalid angle ordering')
    if a.mu < 0 or a.scan_step_deg <= 0: raise ValueError('Invalid mu or scan step')
    p=replace(Parameters(segments=12),young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
    p0=replace(p,magnet_angle_rad=np.deg2rad(90.))
    theta,anchor,ax=initial_configuration(p0)
    if anchor != 8: raise RuntimeError(f'Expected reference anchor=8; got {anchor}')
    # Reconstruct first event with the same continuation as v0.11.
    for angle in np.arange(90.,102.,1.):
        c=evaluate(p,angle,theta,anchor,ax,a)
        theta=c['theta']
    c=evaluate(p,a.first_transfer_deg,theta,anchor,ax,a)
    if abs(c['gaps'][7])>a.transfer_gap_tol_um:
        raise RuntimeError(f'First event: node 7 is not contacting: gap={c["gaps"][7]:.4g} um')
    theta=c['theta']; anchor=7; ax=float(c['nodes'][7,0])
    # Continue with fixed node 7 up to the second event, ignoring v0.10's
    # anchor-only friction screen, which v0.11 established can be misleading.
    scan_angles=list(np.arange(np.ceil(a.first_transfer_deg),a.end_deg+1.e-8,a.scan_step_deg))
    if a.second_start_deg not in scan_angles: scan_angles.append(a.second_start_deg)
    scan_angles=sorted(set(float(x) for x in scan_angles if x>=np.ceil(a.first_transfer_deg)))
    print('v0.12 SECOND CONTACT EVENT — quasi-static candidate, NOT rolling')
    print(f'First assumed anchor transfer: 8->7 at {a.first_transfer_deg:.6f} deg')
    rows=[];prev=None;found=False
    for ang in scan_angles:
        if ang < a.second_start_deg - 1.e-10:
            c=evaluate(p,ang,theta,anchor,ax,a)
            theta=c['theta'];prev=c
            continue
        c=evaluate(p,ang,theta,anchor,ax,a)
        theta=c['theta'];rows.append(as_row(c,'old_anchor7'))
        # signed[1] is anchor normal, signed[2:] correspond to near[] normals.
        n7=float(c['signed'][1]);n6=float(c['signed'][2+c['near'].index(6)]) if 6 in c['near'] else float('nan')
        print(f'{ang:7.3f}° anchor=7 signedN7={n7*1e6:+9.3f} uN  '
              f'signedN6={n6*1e6:+9.3f} uN  gap6={c["gaps"][6]:+.4g} um '
              f'signedres={c["signed_res"]:.2e} coneres={c["cone"]["residual"]:.2e}')
        if prev is not None and prev['angle'] >= a.second_start_deg-1.e-10 and \
           6 in prev['near'] and 6 in c['near'] and float(prev['signed'][1])>0 and n7<=0:
            lo,hi=prev,c
            # The signed normal is used ONLY if force residual remains small;
            # reject ambiguous crossings caused by an inconsistent signed fit.
            for _ in range(a.max_bisect):
                if hi['angle']-lo['angle']<=a.angle_tol_deg:break
                mid=evaluate(p,(lo['angle']+hi['angle'])/2,lo['theta'],7,ax,a)
                if 6 not in mid['near']:
                    raise RuntimeError('Node 6 lost contact while bracketing the event')
                if float(mid['signed'][1])>0:lo=mid
                else:hi=mid
            event=evaluate(p,(lo['angle']+hi['angle'])/2,lo['theta'],7,ax,a)
            found=True;break
        prev=c
    out=Path(__file__).resolve().parent.parent/'results'/'v12_second_transfer.csv'
    if not found:
        print('NO VERIFIED SIGN CROSSING: do not extrapolate or prescribe transfer.')
        save(rows,out);return rows
    print(f'ZERO-CROSSING BRACKET [{lo["angle"]:.6f}, {hi["angle"]:.6f}]°; candidate={event["angle"]:.6f}°')
    if event['signed_res']>a.residual_tol or abs(event['gaps'][6])>a.transfer_gap_tol_um:
        print('REJECT: signed fit residual or successor floor gap unacceptable')
        save(rows,out);return rows
    # World coordinate continuity: new anchor is the old configuration's node 6.
    new_ax=float(event['nodes'][6,0])
    pa=replace(p,magnet_angle_rad=np.deg2rad(event['angle']))
    instant,_,_=anchored_nodes(event['theta'],pa,6,new_ax)
    reset=float(np.max(np.linalg.norm(instant-event['nodes'],axis=1)))*1e6
    post=evaluate(p,event['angle'],event['theta'],6,new_ax,a)
    jump=float(np.max(np.linalg.norm(post['nodes']-event['nodes'],axis=1)))*1e6
    n6=post['cone']['forces'].get(6,(0.,0.))[0]
    n7=post['cone']['forces'].get(7,(0.,0.))[0]
    print(f'TRANSFER TRIAL 7->6 at {event["angle"]:.6f}°: reset={reset:.6g} um, '
          f're-equilibration={jump:.6g} um; new N6={n6*1e6:.3f} uN '
          f'old N7={n7*1e6:.3f} uN; coneres={post["cone"]["residual"]:.3e}')
    # At the event, the previous anchor should become zero-load, within a
    # force tolerance; strong positive node7 support means this is not a clean release.
    accept=bool(reset<=a.jump_tol_um and jump<=a.jump_tol_um and
                post['cone']['residual']<=a.residual_tol and n6>a.normal_tol_n and
                n7<=a.release_normal_tol_uN*1e-6 and
                float(np.min(post['gaps']))>=-a.gap_tol_um)
    rows.append(as_row(event,'event_old'))
    rows.append(as_row(post,'event_new',reset,jump))
    if not accept:
        print('REJECT TRANSFER: continuity, reaction, residual, or release test failed')
        save(rows,out);return rows
    print('ACCEPT CANDIDATE 7->6: checking post-transfer branch')
    theta=post['theta']
    for angle in np.arange(np.ceil(event['angle']),a.end_deg+1.e-8,a.post_step_deg):
        if angle<=event['angle']+1.e-9:continue
        c=evaluate(p,float(angle),theta,6,new_ax,a)
        theta=c['theta'];rows.append(as_row(c,'new_anchor6'))
        n6=c['cone']['forces'].get(6,(0.,0.))[0];n7=c['cone']['forces'].get(7,(0.,0.))[0]
        print(f'{angle:7.3f}° anchor=6 gap7={c["gaps"][7]:+.4f} um '
              f'N6={n6*1e6:.2f} uN N7={n7*1e6:.2f} uN '
              f'coneKKT={c["cone"]["residual"]:.2e}')
        if c['cone']['residual']>a.residual_tol or n6<=a.normal_tol_n:
            print('STOP: new-branch reaction feasibility failed; do not extrapolate')
            break
    save(rows,out)
    print('Candidate quasi-static contact modes only; no slip law or physical rolling certification.')
    return rows


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--segments',type=int,default=12)
    ap.add_argument('--first-transfer-deg',type=float,default=101.808594)
    ap.add_argument('--second-start-deg',type=float,default=144.)
    ap.add_argument('--end-deg',type=float,default=152.)
    ap.add_argument('--scan-step-deg',type=float,default=.5)
    ap.add_argument('--post-step-deg',type=float,default=.5)
    ap.add_argument('--angle-tol-deg',type=float,default=.005)
    ap.add_argument('--max-bisect',type=int,default=16)
    ap.add_argument('--density',type=float,default=1800.)
    ap.add_argument('--mu',type=float,default=.35)
    ap.add_argument('--contact-tol-um',type=float,default=.25)
    ap.add_argument('--transfer-gap-tol-um',type=float,default=.05)
    ap.add_argument('--gap-tol-um',type=float,default=.05)
    ap.add_argument('--jump-tol-um',type=float,default=1.)
    ap.add_argument('--normal-tol-n',type=float,default=1e-12)
    ap.add_argument('--release-normal-tol-uN',type=float,default=1.)
    ap.add_argument('--residual-tol',type=float,default=.01)
    ap.add_argument('--maxiter',type=int,default=1500)
    a=ap.parse_args();run(a)

if __name__=='__main__':main()
