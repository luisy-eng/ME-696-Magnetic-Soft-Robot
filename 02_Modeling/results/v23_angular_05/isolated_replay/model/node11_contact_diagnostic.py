"""ME696 v0.17: candidate node12->11 support-transfer benchmark.

Replays v0.16 in-memory through 361 degrees (without overwriting its CSV),
refines signed N12=0 on the 12-anchored branch, and tests a world-position-
preserving transfer to node11. This is a quasi-static contact-mode screen,
NOT validated rolling or a coupled frictional contact solver.
"""
from __future__ import annotations
import argparse, contextlib, csv, io, sys
from pathlib import Path
from dataclasses import replace
import numpy as np
from magnetic_strip import Parameters
from contact_equilibrium_v08 import solve_angle, anchored_nodes
from multicontact_friction_v11 import cone_audit
from contact_transfer_v09 import signed_forces
import node0_release_v16 as v16


def replay_reference():
    captured=[]
    orig_solve=v16.solve_angle
    orig_write=v16.write
    orig_argv=sys.argv[:]
    def capture(p,theta,anchor,x,density,maxiter):
        result=orig_solve(p,theta,anchor,x,density,maxiter)
        angle=np.rad2deg(p.magnet_angle_rad)
        if anchor==12 and angle>=359.0-1e-6:
            captured.append(dict(angle=float(angle),p=p,theta=result[0].x.copy(),
                                 nodes=result[1].copy(),x=float(x),ok=bool(result[0].success),
                                 mingap=result[4]))
        return result
    try:
        v16.solve_angle=capture
        v16.write=lambda rows: None
        sys.argv=['node0_release_v16.py','--end-deg','361','--step-deg','0.5']
        sink=io.StringIO()
        with contextlib.redirect_stdout(sink):
            v16.main()
        output=sink.getvalue()
        print('REFERENCE v0.16 REPLAY:')
        for line in output.splitlines():
            if line.startswith(('EVENT N0','TRANSFER 0','POST-RELEASE','360.000','360.500','361.000','STOP:')):
                print('  '+line)
    finally:
        v16.solve_angle=orig_solve
        v16.write=orig_write
        sys.argv=orig_argv
    before=[r for r in captured if abs(r['angle']-360.5)<1e-5]
    after=[r for r in captured if abs(r['angle']-361.)<1e-5]
    if not before or not after:
        raise RuntimeError('Failed to capture v0.16 node12 branch at 360.5 and 361 degrees')
    return before[-1],after[-1]


def signed12(theta,nodes,p,density):
    f,r=signed_forces(theta,nodes,p,12,[11],density)
    return float(f[1]),float(f[2]),float(r)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--end-deg',type=float,default=370.)
    ap.add_argument('--step-deg',type=float,default=.5)
    ap.add_argument('--mu',type=float,default=.35)
    ap.add_argument('--density',type=float,default=1800.)
    ap.add_argument('--maxiter',type=int,default=1500)
    ap.add_argument('--residual-tol',type=float,default=.01)
    ap.add_argument('--gap-tol-um',type=float,default=.05)
    ap.add_argument('--contact-tol-um',type=float,default=.25)
    ap.add_argument('--jump-tol-um',type=float,default=1.)
    args=ap.parse_args()
    if args.end_deg<361 or args.step_deg<=0 or args.mu<=0:
        ap.error('end >=361, step>0, mu>0 required')
    print('v0.17 NODE12 -> NODE11 SUPPORT TRANSFER | CANDIDATE ONLY, NOT ROLLING',flush=True)
    lo,hi=replay_reference()
    pbase=replace(Parameters(segments=12),young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
    fl0,fn0,rr0=signed12(lo['theta'],lo['nodes'],lo['p'],args.density)
    fl1,fn1,rr1=signed12(hi['theta'],hi['nodes'],hi['p'],args.density)
    print(f'BRACKET: 360.5 deg N12={fl0*1e6:+.6f}uN N11={fn0*1e6:+.6f}uN; 361.0 deg N12={fl1*1e6:+.6f}uN N11={fn1*1e6:+.6f}uN')
    if not (fl0>0 and fl1<0 and fn0>0 and fn1>0):
        print('STOP: no valid signed normal transition bracket');return
    x12=lo['x']
    # Refine on the same fixed-node12 equilibrium branch.
    for _ in range(12):
        if hi['angle']-lo['angle']<=.004:break
        angle=(lo['angle']+hi['angle'])/2
        pa=replace(pbase,magnet_angle_rad=np.deg2rad(angle))
        rr,nodes,_,_,gap=solve_angle(pa,lo['theta'],12,x12,args.density,args.maxiter)
        if not rr.success or gap < -args.gap_tol_um:
            print(f'STOP: bracket optimization failed at {angle:.6f}');return
        old_n,new_n,residual=signed12(rr.x,nodes,pa,args.density)
        if residual>args.residual_tol:
            print(f'STOP: signed fit residual={residual:.3e} at {angle:.6f}');return
        state=dict(angle=angle,p=pa,theta=rr.x.copy(),nodes=nodes.copy(),x=x12)
        if old_n>0:lo=state
        else:hi=state
    angle=(lo['angle']+hi['angle'])/2
    pa=replace(pbase,magnet_angle_rad=np.deg2rad(angle))
    rr,old,_,_,oldgap=solve_angle(pa,lo['theta'],12,x12,args.density,args.maxiter)
    n12_signed,n11_signed,signed_res=signed12(rr.x,old,pa,args.density)
    gap11=float((old[11,1]-pa.thickness_m/2)*1e6)
    print(f'EVENT bracket [{lo["angle"]:.6f}, {hi["angle"]:.6f}] trial={angle:.6f}° signedN12={n12_signed*1e6:+.6f}uN signedN11={n11_signed*1e6:+.6f}uN gap11={gap11:+.6f}um signedres={signed_res:.3e}')
    if abs(gap11)>args.contact_tol_um or n11_signed<=0:
        print('STOP: node11 is not a candidate supporting contact at the event');return
    x11=float(old[11,0])
    snap,_,_=anchored_nodes(rr.x,pa,11,x11)
    reset_um=float(np.max(np.linalg.norm(snap-old,axis=1))*1e6)
    result,post,_,_,mingap=solve_angle(pa,rr.x,11,x11,args.density,args.maxiter)
    jump_um=float(np.max(np.linalg.norm(post-old,axis=1))*1e6)
    cc=cone_audit(result.x,post,pa,11,args.density,args.mu,args.contact_tol_um)
    n11=float(cc['forces'].get(11,(0,0))[0])
    n12=float(cc['forces'].get(12,(0,0))[0])
    eventok=bool(result.success and mingap>=-args.gap_tol_um and reset_um<=args.jump_tol_um and jump_um<=args.jump_tol_um and n11>0 and cc['residual']<=args.residual_tol)
    print(f'TRANSFER 12->11 reset={reset_um:.6g}um jump={jump_um:.6g}um N11={n11*1e6:+.3f}uN N12={n12*1e6:+.3f}uN cone={cc["residual"]:.3e} candidate={eventok}',flush=True)
    rows=[]
    def log(ang,theta,nodes,gap,cone,accepted,phase,jump=float('nan')):
        gaps=(nodes[:,1]-pa.thickness_m/2)*1e6
        ns11=float(cone['forces'].get(11,(0,0))[0]);ns12=float(cone['forces'].get(12,(0,0))[0])
        rows.append(dict(phase=phase,angle_deg=ang,anchor=11,contact_nodes=';'.join(map(str,cone['active'])),
               node11_gap_um=float(gaps[11]),node12_gap_um=float(gaps[12]),min_gap_um=float(gap),
               N11_uN=ns11*1e6,N12_uN=ns12*1e6,cone_residual=float(cone['residual']),
               node11_x_mm=nodes[11,0]*1e3,node12_x_mm=nodes[12,0]*1e3,jump_um=jump,
               accepted=accepted,physics_certified=False))
    log(angle,result.x,post,mingap,cc,eventok,'transfer',jump_um)
    if eventok:
        theta=result.x.copy()
        for ang in np.arange(np.ceil(angle/args.step_deg)*args.step_deg,args.end_deg+1e-8,args.step_deg):
            if ang<=angle:continue
            pa=replace(pbase,magnet_angle_rad=np.deg2rad(float(ang)))
            sr,nodes,_,_,gap=solve_angle(pa,theta,11,x11,args.density,args.maxiter)
            cc=cone_audit(sr.x,nodes,pa,11,args.density,args.mu,args.contact_tol_um)
            n11=float(cc['forces'].get(11,(0,0))[0]);n12=float(cc['forces'].get(12,(0,0))[0])

            if 367.0 <= ang <= 368.0:
                gaps = (nodes[:,1] - pa.thickness_m/2)*1e6
                near = [
                    j for j in range(pa.segments+1)
                    if j != 11 and gaps[j] <= args.contact_tol_um
                ]

                signed, signed_res = signed_forces(
                    sr.x, nodes, pa, 11, near, args.density
                )

                print("\n=== CONTACT DIAGNOSTIC ===")
                print(f"Angle: {ang:.3f} deg")
                print("Solver success:", sr.success)
                print("Nearby contacts:", near)

                for j, gap_um in enumerate(gaps):
                    print(f"Node {j:2d}: {gap_um:+.6f} um")

                print(f"Signed N11: {signed[1]*1e6:+.6f} uN")

                for j, force in zip(near, signed[2:]):
                    print(f"Signed N{j}: {force*1e6:+.6f} uN")

                print(f"Signed residual: {signed_res:.6e}")
                print(f"Cone residual: {cc['residual']:.6e}")
                print("==========================\n")

            ok=bool(sr.success and gap>=-args.gap_tol_um and n11>0 and cc['residual']<=args.residual_tol)
            print(f'{ang:7.3f} deg node12 gap={(nodes[12,1]-pa.thickness_m/2)*1e6:+.4f}um N11={n11*1e6:+.3f}uN N12={n12*1e6:+.3f}uN cone={cc["residual"]:.3e} candidate={ok}',flush=True)
            log(float(ang),sr.x,nodes,gap,cc,ok,'node11_branch')
            if not ok:
                print('STOP: node11-supported mode failed acceptance screen');break
            theta=sr.x.copy()
    else:
        print('STOP: transfer event did not pass numerical screens')
    out=Path(__file__).resolve().parent.parent/'results';out.mkdir(exist_ok=True,parents=True)
    path=out/'v17_node12_to11_trial.csv'
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print('SAVED:',path)
    print('LIMITATION: reconstructed Coulomb-cone forces, fixed new anchor, no coupled stick/slip dynamics, no rolling certification.')

if __name__=='__main__':main()
