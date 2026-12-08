"""ME696 v0.16: candidate node-0 sliding-contact detachment to node-12 support.

Diagnostic only. Uses v0.15 assumed negative-X sliding branch and detects a
signed N0=0 crossing. Releases node 0 vertical contact and tests the v0.8
node-12 anchored equilibrium at the event and subsequent magnet angles.
Not a dynamic/contact-complementarity or certified rolling model.
"""
from __future__ import annotations
import argparse,csv
from dataclasses import replace
from pathlib import Path
import numpy as np
from magnetic_strip import Parameters
from contact_equilibrium_v08 import (ENERGY_SCALE,world_nodes,total_energy,
    finite_difference,anchored_nodes,solve_angle)
from multicontact_friction_v11 import cone_audit
from sliding_trial_v15 import get_reference,solve_mode,geom


def signed_sliding(q,p,density,mu,slip_sign):
    n=p.segments;L=p.length_m;ds=L/n
    pts=geom(q,p)
    full=np.r_[q[:n],q[n],pts[0,1]/L]
    def e(v):
        return ENERGY_SCALE*total_energy(v[:n],p,world_nodes(v[:n],p,v[n]*L,v[n+1]*L),density)
    grad=finite_difference(e,full)
    def jx(j):
        a=np.zeros(n+2);a[:j]=-(ds/L)*np.sin(q[:j]);a[n]=1.;return a
    def jz(j):
        a=np.zeros(n+2);a[:j]=(ds/L)*np.cos(q[:j]);a[n+1]=1.;return a
    A=np.column_stack([jz(0)-slip_sign*mu*jx(0),jz(n),jx(n)])
    w,*_=np.linalg.lstsq(A,grad,rcond=None)
    f=w/(ENERGY_SCALE*L)
    r=np.linalg.norm(A@w-grad)/max(np.linalg.norm(grad),1e-10)
    return f,float(r)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--end-deg',type=float,default=350.)
    ap.add_argument('--step-deg',type=float,default=.5)
    ap.add_argument('--mu',type=float,default=.35)
    ap.add_argument('--density',type=float,default=1800.)
    ap.add_argument('--residual-tol',type=float,default=.01)
    ap.add_argument('--gap-tol-um',type=float,default=.05)
    ap.add_argument('--jump-tol-um',type=float,default=1.)
    args=ap.parse_args()
    if args.end_deg<340 or args.step_deg<=0 or args.mu<=0:ap.error('end >= 340, step >0, mu >0 required')
    p=replace(Parameters(segments=12),young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
    print('v0.16 NODE-0 DETACHMENT TRIAL | assumed v0.15 slip mode; NOT verified rolling')
    ref=get_reference(326.)
    q=np.r_[ref['theta'],ref['nodes'][0,0]/p.length_m]
    x12=float(ref['nodes'][-1,0]);x0=float(ref['nodes'][0,0]);N=ref['cone']['forces'].get(0,(50e-6,0))[0]
    s=-1;prev=None;event=None;rows=[]
    # Include intermediate half-degree states to resolve the force crossing; no extrapolation.
    angles=list(np.arange(326.5,340.01,.5))
    for angle in angles:
        pa=replace(p,magnet_angle_rad=np.deg2rad(angle))
        qnew,nodes,trial,_=solve_mode(q,pa,x12,x0,N,args.mu,s,args.density)
        if not trial['success'] or trial['eq_gap_um']>args.gap_tol_um or trial['min_gap_um'] < -args.gap_tol_um:
            print(f'STOP: sliding geometry invalid at {angle:.3f} deg');break
        f,res=signed_sliding(qnew,pa,args.density,args.mu,s)
        print(f'{angle:7.3f} deg signed N0={f[0]*1e6:+9.3f} uN signedres={res:.3e} dx0={trial["x0_shift_um"]:+.3f} um') if angle>=338 else None
        if res>args.residual_tol:
            print(f'STOP: signed fit residual {res:.3e} exceeds threshold at {angle:g}');break
        rows.append(dict(phase='sliding_diagnostic',angle_deg=angle,anchor='0_slide_12_stick',
            signed_N0_uN=f[0]*1e6,signed_N12_uN=f[1]*1e6,signed_residual=res,
            node0_gap_um=float((nodes[0,1]-p.thickness_m/2)*1e6),
            min_gap_um=trial['min_gap_um'],node0_x_mm=nodes[0,0]*1e3,
            node12_x_mm=nodes[12,0]*1e3,cone_residual=float('nan'),
            jump_um=float('nan'),accepted=False,physics_certified=False))
        # On the negative signed reaction, find event with an interpolation of states.
        if prev is not None and prev['N0']>0 and f[0]<=0:
            lo=prev;hi=dict(angle=angle,q=qnew.copy(),nodes=nodes.copy(),N0=float(f[0]))
            for _ in range(12):
                if hi['angle']-lo['angle']<.004:break
                a=(lo['angle']+hi['angle'])/2
                pp=replace(p,magnet_angle_rad=np.deg2rad(a))
                qm,pm,rm,_=solve_mode(lo['q'],pp,x12,float(lo['nodes'][0,0]),max(lo['N0'],1e-12),args.mu,s,args.density)
                fm,sr=signed_sliding(qm,pp,args.density,args.mu,s)
                if not rm['success'] or rm['eq_gap_um']>args.gap_tol_um or sr>args.residual_tol:
                    print('STOP: event bracket failed numerical check');return
                data=dict(angle=a,q=qm.copy(),nodes=pm.copy(),N0=float(fm[0]))
                if fm[0]>0:lo=data
                else:hi=data
            # event state is evaluated from last positive state at bracket midpoint
            a=(lo['angle']+hi['angle'])/2
            pp=replace(p,magnet_angle_rad=np.deg2rad(a))
            qm,pm,rm,_=solve_mode(lo['q'],pp,x12,float(lo['nodes'][0,0]),max(lo['N0'],1e-12),args.mu,s,args.density)
            fm,sr=signed_sliding(qm,pp,args.density,args.mu,s)
            event=dict(angle=a,q=qm,nodes=pm,N0=float(fm[0]),sres=sr,bracket=(lo['angle'],hi['angle']))
            break
        prev=dict(angle=angle,q=qnew.copy(),nodes=nodes.copy(),N0=float(f[0]))
        q=qnew;x0=float(nodes[0,0]);N=max(trial['N0_uN']*1e-6,1e-12)
    if event is None:
        print('NO RELEASE EVENT FOUND; no post-release continuation attempted')
        write(rows);return
    a=event['angle'];pp=replace(p,magnet_angle_rad=np.deg2rad(a))
    # No arbitrary translation: the new anchor is pinned at its current location.
    x12_event=float(event['nodes'][12,0]);theta=event['q'][:p.segments].copy()
    snap,_,_=anchored_nodes(theta,pp,12,x12_event)
    reset=float(np.max(np.linalg.norm(snap-event['nodes'],axis=1))*1e6)
    res,post,_,_,gap=solve_angle(pp,theta,12,x12_event,args.density,1500)
    jump=float(np.max(np.linalg.norm(post-event['nodes'],axis=1))*1e6)
    cone=cone_audit(res.x,post,pp,12,args.density,args.mu,.25)
    n12=cone['forces'].get(12,(0.,0.))[0]
    n0=cone['forces'].get(0,(0.,0.))[0]
    print(f'EVENT N0 signed crossing bracket [{event["bracket"][0]:.6f}, {event["bracket"][1]:.6f}] deg, trial angle={a:.6f}')
    print(f'TRANSFER 0 sliding -> 12 support | reset={reset:.6g} um | jump={jump:.6g} um | N12={n12*1e6:.4f} uN N0={n0*1e6:.4f} uN cone={cone["residual"]:.3e}')
    accepted=bool(res.success and gap>=-args.gap_tol_um and reset<=args.jump_tol_um and jump<=args.jump_tol_um and n12>0 and cone['residual']<=args.residual_tol)
    print('POST-RELEASE EVENT SCREEN:', 'ACCEPT CANDIDATE' if accepted else 'REJECT')
    rows.append(dict(phase='release_trial',angle_deg=a,anchor=12,signed_N0_uN=event['N0']*1e6,signed_N12_uN=float('nan'),signed_residual=event['sres'],node0_gap_um=(post[0,1]-p.thickness_m/2)*1e6,min_gap_um=gap,node0_x_mm=post[0,0]*1e3,node12_x_mm=post[12,0]*1e3,cone_residual=cone['residual'],jump_um=jump,accepted=accepted,physics_certified=False))
    if accepted:
        theta=res.x.copy()
        for angle in np.arange(340.,args.end_deg+1e-7,args.step_deg):
            if angle<=a:continue
            pa=replace(p,magnet_angle_rad=np.deg2rad(angle))
            rr,nodes,_,_,mingap=solve_angle(pa,theta,12,x12_event,args.density,1500)
            cc=cone_audit(rr.x,nodes,pa,12,args.density,args.mu,.25)
            g0=float((nodes[0,1]-p.thickness_m/2)*1e6)

            if 360.0 <= angle <= 361.0:
                from contact_transfer_v09 import signed_forces

                gaps_um = (
                    nodes[:, 1] - p.thickness_m / 2
                ) * 1e6

                near = [
                    j for j in range(p.segments + 1)
                    if j != 12 and gaps_um[j] <= 0.25
                ]

                signed, signed_res = signed_forces(
                    rr.x, nodes, pa, 12, near, args.density
                )

                print("\n=== NODE 12 SUPPORT DIAGNOSTIC ===")
                print(f"Angle: {angle:.3f} degrees")
                print("Solver success:", rr.success)
                print("Solver message:", rr.message)
                print("Near-floor secondary contacts:", near)

                for j, g in enumerate(gaps_um):
                    print(f"Node {j:2d}: {g:+.6f} um")

                print(
                    "Signed N12:",
                    f"{signed[1] * 1e6:+.6f} uN"
                )

                for j, f in zip(near, signed[2:]):
                    print(
                        f"Signed N{j}:",
                        f"{f * 1e6:+.6f} uN"
                    )

                print(
                    "Signed-fit residual:",
                    f"{signed_res:.6e}"
                )
                print(
                    "Cone-fit residual:",
                    f"{cc['residual']:.6e}"
                )
                print("==================================\n")
            n12=cc['forces'].get(12,(0.,0.))[0]
            good=bool(rr.success and mingap>=-args.gap_tol_um and cc['residual']<=args.residual_tol and n12>0 and g0>=-args.gap_tol_um)
            print(f'{angle:7.3f} deg node0 gap={g0:+.4f} um N12={n12*1e6:+.3f} uN cone={cc["residual"]:.3e} candidate={good}')
            rows.append(dict(phase='node12_branch',angle_deg=angle,anchor=12,signed_N0_uN=float('nan'),signed_N12_uN=float('nan'),signed_residual=float('nan'),node0_gap_um=g0,min_gap_um=mingap,node0_x_mm=nodes[0,0]*1e3,node12_x_mm=nodes[12,0]*1e3,cone_residual=cc['residual'],jump_um=float('nan'),accepted=good,physics_certified=False))
            if not good:
                print('STOP: node12-supported mode failed acceptance screen');break
            theta=rr.x.copy()
    write(rows)
    print('LIMITATION: single fixed support at node12 and post-fit contact forces; no validated motion or rolling.')


def write(rows):
    if not rows:return
    out=Path(__file__).resolve().parent.parent/'results';out.mkdir(parents=True,exist_ok=True)
    path=out/'v16_release_trial.csv'
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print('SAVED:',path)

if __name__=='__main__':main()
