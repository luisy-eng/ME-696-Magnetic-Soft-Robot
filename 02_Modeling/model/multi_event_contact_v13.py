"""ME696 v0.13: multi-event quasi-static anchor switching, diagnostics ONLY.

Uses corrected v0.8 geometry, v0.9 signed reactions and v0.11 Coulomb-cone
force fit. Automatically detects successive LOSS OF SIGNED ANCHOR NORMAL,
chooses a nearby positive-reaction support and checks world continuity.
No slip integration, true multi-contact KKT solve or certified rolling.
Run: python3 model/multi_event_contact_v13.py --end-deg 165 --step-deg 0.5
"""
from __future__ import annotations
import argparse, csv
from dataclasses import replace
from pathlib import Path
import numpy as np
from magnetic_strip import Parameters
from contact_equilibrium_v08 import initial_configuration, solve_angle, anchored_nodes
from contact_transfer_v09 import signed_forces
from multicontact_friction_v11 import cone_audit


def evaluate(p, angle, theta, anchor, ax, a):
    pa=replace(p,magnet_angle_rad=np.deg2rad(float(angle)))
    res,nodes,tx,_,gap=solve_angle(pa,theta,anchor,ax,a.density,a.maxiter)
    if not res.success or gap < -a.gap_tol_um:
        raise RuntimeError(f'optimizer/nonpenetration failure at {angle:.6f} deg (anchor {anchor}): {res.message}; gap={gap:.4g} um')
    gaps=(nodes[:,1]-p.thickness_m/2)*1e6
    near=[j for j in range(p.segments+1) if j!=anchor and gaps[j]<=a.contact_tol_um]
    signed,sres=signed_forces(res.x,nodes,pa,anchor,near,a.density)
    cone=cone_audit(res.x,nodes,pa,anchor,a.density,a.mu,a.contact_tol_um)
    return dict(angle=float(angle),theta=res.x.copy(),nodes=nodes,tx=float(tx),anchor=anchor,ax=float(ax),
                gaps=gaps,near=near,signed=signed,sres=float(sres),cone=cone)


def save(rows, events):
    root=Path(__file__).resolve().parent.parent/'results';root.mkdir(exist_ok=True,parents=True)
    for name,values in [('v13_contact_states.csv',rows),('v13_contact_events.csv',events)]:
        path=root/name
        if values:
            with path.open('w',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=list(values[0]));writer.writeheader();writer.writerows(values)
        print('SAVED:',path)


def state_row(c,phase):
    forces=c['cone']['forces']
    return dict(angle_deg=c['angle'],phase=phase,anchor=c['anchor'],anchor_world_x_mm=c['ax']*1e3,
                reference_x_mm=c['tx']*1e3,near_nodes=';'.join(map(str,c['near'])),
                min_gap_um=float(np.min(c['gaps'])),signed_anchor_N_uN=float(c['signed'][1])*1e6,
                signed_residual=c['sres'],cone_residual=c['cone']['residual'],
                cone_forces=';'.join(f'{j}:N={N*1e6:.6g}uN,T={T*1e6:.6g}uN' for j,(N,T) in forces.items()),
                physics_certified=False)


def run(a):
    if a.segments!=12: raise ValueError('Validated only with 12 reference segments')
    if a.start_deg!=90 or a.end_deg<=a.start_deg or a.step_deg<=0 or a.mu<0: raise ValueError('Invalid range/friction')
    p=replace(Parameters(segments=a.segments),young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
    p0=replace(p,magnet_angle_rad=np.deg2rad(a.start_deg))
    theta,anchor,ax=initial_configuration(p0)
    rows=[];events=[];angles=np.arange(a.start_deg,a.end_deg+a.step_deg*.25,a.step_deg)
    prev=evaluate(p,float(angles[0]),theta,anchor,ax,a)
    print(f'v0.13 MULTI-EVENT CONTACT SCREEN | initial anchor {anchor} | NOT ROLLING')
    rows.append(state_row(prev,'branch'))
    for angle in angles[1:]:
        try: curr=evaluate(p,float(angle),prev['theta'],anchor,ax,a)
        except Exception as e:
            print('STOP:',e);break
        previous_normal=float(prev['signed'][1]);current_normal=float(curr['signed'][1])
        # Signed fit must be reliable for force-driven detection.
        if curr['sres']>a.signed_residual_tol:
            print(f'STOP {angle:.3f} deg: unreliable signed fit {curr["sres"]:.3e}');break
        if previous_normal>0 and current_normal<=0:
            lo,hi=prev,curr
            for _ in range(a.max_bisect):
                if hi['angle']-lo['angle']<=a.angle_tol_deg:break
                try: mid=evaluate(p,(lo['angle']+hi['angle'])/2,lo['theta'],anchor,ax,a)
                except Exception as e:
                    print('STOP event localization:',e);save(rows,events);return rows,events
                if mid['sres']>a.signed_residual_tol:
                    print('STOP: unreliable signed force fit while localizing event');save(rows,events);return rows,events
                if float(mid['signed'][1])>0:lo=mid
                else:hi=mid
            event=evaluate(p,(lo['angle']+hi['angle'])/2,lo['theta'],anchor,ax,a)
            # Candidates must already contact ground, carry positive signed support,
            # and be directly adjacent to the anchor (do not jump contacts).
            candidates=[]
            for j,N in zip(event['near'],event['signed'][2:]):
                if abs(j-anchor)==1 and N>a.normal_tol_n and abs(event['gaps'][j])<=a.transfer_gap_tol_um:
                    candidates.append((float(N),int(j)))
            if not candidates:
                print(f'STOP {event["angle"]:.6f}: no supporting adjacent contact; candidates {event["near"]}')
                save(rows,events);return rows,events
            _,successor=max(candidates)
            new_ax=float(event['nodes'][successor,0]);pa=replace(p,magnet_angle_rad=np.deg2rad(event['angle']))
            reset_nodes,_,_=anchored_nodes(event['theta'],pa,successor,new_ax)
            reset_um=float(np.max(np.linalg.norm(reset_nodes-event['nodes'],axis=1))*1e6)
            post=evaluate(p,event['angle'],event['theta'],successor,new_ax,a)
            jump_um=float(np.max(np.linalg.norm(post['nodes']-event['nodes'],axis=1))*1e6)
            new_N=post['cone']['forces'].get(successor,(0.,0.))[0]
            old_N=post['cone']['forces'].get(anchor,(0.,0.))[0]
            # Do not accept if old support still materially required or cone fit fails.
            accepted=bool(reset_um<=a.jump_tol_um and jump_um<=a.jump_tol_um and
                          post['cone']['residual']<=a.cone_residual_tol and
                          new_N>a.normal_tol_n and old_N<=a.release_normal_tol_uN*1e-6 and
                          np.min(post['gaps'])>=-a.gap_tol_um)
            ev=dict(angle_deg=event['angle'],old_anchor=anchor,new_anchor=successor,
                    bracket_low_deg=lo['angle'],bracket_high_deg=hi['angle'],
                    signed_anchor_N_uN=event['signed'][1]*1e6,reset_um=reset_um,jump_um=jump_um,
                    post_cone_residual=post['cone']['residual'],post_new_N_uN=new_N*1e6,
                    post_old_N_uN=old_N*1e6,accepted=accepted,physical_transfer_certified=False)
            events.append(ev);rows.append(state_row(event,'pre_event'))
            print(f'EVENT {anchor}->{successor} at {event["angle"]:.6f} deg '
                  f'(bracket {lo["angle"]:.6f}-{hi["angle"]:.6f}), '
                  f'reset={reset_um:.4g}um jump={jump_um:.4g}um '
                  f'cone={post["cone"]["residual"]:.2e} accepted={accepted}')
            if not accepted:
                print('STOP: candidate transfer rejected');break
            rows.append(state_row(post,'post_event'))
            anchor=successor;ax=new_ax;prev=post
            # Re-solve the current grid angle on the new anchor branch.
            curr=evaluate(p,float(angle),prev['theta'],anchor,ax,a)
        if curr['cone']['residual']>a.cone_residual_tol:
            print(f'STOP {angle:.3f} deg: Coulomb-cone force fit residual {curr["cone"]["residual"]:.3e}');break
        if curr['signed'][1] <= -a.signed_normal_tolerance_uN*1e-6:
            print(f'STOP {angle:.3f} deg: old anchor signed N remains negative after switch');break
        rows.append(state_row(curr,'branch'));prev=curr
        if abs(round(angle/a.print_every_deg)*a.print_every_deg-angle)<a.step_deg*.3:
            print(f'{angle:7.3f} deg anchor={anchor} contacts={curr["cone"]["active"]} '
                  f'signedN={curr["signed"][1]*1e6:+.3f}uN cone={curr["cone"]["residual"]:.2e}')
    save(rows,events)
    print(f'Events accepted: {sum(e["accepted"] for e in events)} | Last recorded angle: {rows[-1]["angle_deg"]:.3f} deg')
    print('NOTE: approximate reaction fitting, discretized contact, NO slip/contact dynamics or rolling validation.')
    return rows,events


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--segments',type=int,default=12)
    ap.add_argument('--start-deg',type=float,default=90.)
    ap.add_argument('--end-deg',type=float,default=240.)
    ap.add_argument('--step-deg',type=float,default=.5)
    ap.add_argument('--print-every-deg',type=float,default=5.)
    ap.add_argument('--density',type=float,default=1800.)
    ap.add_argument('--mu',type=float,default=.35)
    ap.add_argument('--maxiter',type=int,default=1500)
    ap.add_argument('--gap-tol-um',type=float,default=.05)
    ap.add_argument('--contact-tol-um',type=float,default=.25)
    ap.add_argument('--transfer-gap-tol-um',type=float,default=.05)
    ap.add_argument('--jump-tol-um',type=float,default=1.)
    ap.add_argument('--cone-residual-tol',type=float,default=.01)
    ap.add_argument('--signed-residual-tol',type=float,default=.01)
    ap.add_argument('--normal-tol-n',type=float,default=1e-12)
    ap.add_argument('--release-normal-tol-uN',type=float,default=1.)
    ap.add_argument('--signed-normal-tolerance-uN',type=float,default=.05)
    ap.add_argument('--angle-tol-deg',type=float,default=.005)
    ap.add_argument('--max-bisect',type=int,default=18)
    args=ap.parse_args();run(args)
if __name__=='__main__':main()
