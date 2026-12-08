"""ME696 v0.18: candidate node11 -> node10 equilibrium support-transfer benchmark.

Replays the earlier branch in memory (no previous-version CSV overwrite), brackets
signed node11 normal crossing, preserves the new anchor's world position, and
screens a node10-supported equilibrium continuation. NOT validated locomotion.
"""
from __future__ import annotations
import argparse, contextlib, csv, io, sys
from dataclasses import replace
from pathlib import Path
import numpy as np
from magnetic_strip import Parameters
from contact_equilibrium_v08 import solve_angle, anchored_nodes
from multicontact_friction_v11 import cone_audit
from contact_transfer_v09 import signed_forces
import node12_to11_transfer_v17 as v17


def reference_states(density, mu):
    """Capture actual v17 node11 branch states without writing its CSV."""
    captured=[]
    orig_solve=v17.solve_angle
    orig_write=None
    orig_argv=sys.argv[:]
    orig_writer=csv.DictWriter
    # v17 writes a CSV directly, unlike v16's overridable write function.
    # Temporarily redirect Path.open only for its specific result file.
    orig_open=Path.open
    def safe_open(path, *args, **kwargs):
        if path.name=='v17_node12_to11_trial.csv' and args and 'w' in args[0]:
            return io.StringIO()
        return orig_open(path,*args,**kwargs)
    def capture(p,theta,anchor,x,density_,maxiter):
        result=orig_solve(p,theta,anchor,x,density_,maxiter)
        angle=float(np.rad2deg(p.magnet_angle_rad))
        if anchor==11 and 367.0-1e-6<=angle<=368.0+1e-6:
            captured.append(dict(angle=angle,p=p,theta=result[0].x.copy(),
                                 nodes=result[1].copy(),x=float(x),ok=bool(result[0].success),
                                 mingap=float(result[4])))
        return result
    try:
        v17.solve_angle=capture
        Path.open=safe_open
        sys.argv=['node12_to11_transfer_v17.py','--end-deg','368',
                  '--step-deg','0.5','--mu',str(mu),'--density',str(density)]
        sink=io.StringIO()
        with contextlib.redirect_stdout(sink):
            v17.main()
        print('REFERENCE v0.17 REPLAY:')
        for line in sink.getvalue().splitlines():
            if line.startswith(('EVENT bracket','TRANSFER 12','367.000','367.500','368.000','STOP:')):
                print('  '+line)
    finally:
        v17.solve_angle=orig_solve
        Path.open=orig_open
        sys.argv=orig_argv
    lo=[x for x in captured if abs(x['angle']-367.5)<1e-5]
    hi=[x for x in captured if abs(x['angle']-368.)<1e-5]
    if not lo or not hi:
        raise RuntimeError('Could not capture node11 branch at both 367.5 and 368 degrees')
    return lo[-1],hi[-1]


def signed11(theta,nodes,p,density):
    f,r=signed_forces(theta,nodes,p,11,[10],density)
    return float(f[1]),float(f[2]),float(r)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--end-deg',type=float,default=375.)
    ap.add_argument('--step-deg',type=float,default=.5)
    ap.add_argument('--mu',type=float,default=.35)
    ap.add_argument('--density',type=float,default=1800.)
    ap.add_argument('--maxiter',type=int,default=1500)
    ap.add_argument('--residual-tol',type=float,default=.01)
    ap.add_argument('--gap-tol-um',type=float,default=.05)
    ap.add_argument('--contact-tol-um',type=float,default=.25)
    ap.add_argument('--jump-tol-um',type=float,default=1.)
    args=ap.parse_args()
    if args.end_deg<368 or args.step_deg<=0 or args.mu<=0:
        ap.error('end>=368, step>0, mu>0 required')
    print('v0.18 NODE11 -> NODE10 SUPPORT TRANSFER | CANDIDATE ONLY, NOT ROLLING',flush=True)
    lo,hi=reference_states(args.density,args.mu)
    pbase=replace(Parameters(segments=12),young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
    nlo,n10lo,rlo=signed11(lo['theta'],lo['nodes'],lo['p'],args.density)
    nhi,n10hi,rhi=signed11(hi['theta'],hi['nodes'],hi['p'],args.density)
    print(f'BRACKET: 367.5 deg N11={nlo*1e6:+.6f}uN N10={n10lo*1e6:+.6f}uN; 368.0 deg N11={nhi*1e6:+.6f}uN N10={n10hi*1e6:+.6f}uN')
    if not (nlo>0 and nhi<0 and n10lo>0 and n10hi>0 and rlo<=args.residual_tol and rhi<=args.residual_tol):
        print('STOP: no admissible signed reaction bracket');return
    x11=lo['x']
    for _ in range(14):
        if hi['angle']-lo['angle']<=.004:break
        angle=(lo['angle']+hi['angle'])/2
        pa=replace(pbase,magnet_angle_rad=np.deg2rad(angle))
        rr,nodes,_,_,gap=solve_angle(pa,lo['theta'],11,x11,args.density,args.maxiter)
        if not rr.success or gap < -args.gap_tol_um:
            print(f'STOP: bracket equilibrium failed at {angle:.6f}');return
        old_n,new_n,sres=signed11(rr.x,nodes,pa,args.density)
        if sres>args.residual_tol:
            print(f'STOP: signed residual {sres:.3e} at {angle:.6f}');return
        state=dict(angle=angle,p=pa,theta=rr.x.copy(),nodes=nodes.copy(),x=x11)
        if old_n>0:lo=state
        else:hi=state
    angle=(lo['angle']+hi['angle'])/2
    pa=replace(pbase,magnet_angle_rad=np.deg2rad(angle))
    rr,old,_,_,oldgap=solve_angle(pa,lo['theta'],11,x11,args.density,args.maxiter)
    n11signed,n10signed,sres=signed11(rr.x,old,pa,args.density)
    gap10=(old[10,1]-pa.thickness_m/2)*1e6
    print(f'EVENT bracket [{lo["angle"]:.6f}, {hi["angle"]:.6f}] trial={angle:.6f}° signedN11={n11signed*1e6:+.6f}uN signedN10={n10signed*1e6:+.6f}uN gap10={gap10:+.6f}um signedres={sres:.3e}')
    if abs(gap10)>args.contact_tol_um or n10signed<=0 or abs(n11signed)>1e-6:
        print('STOP: node10 contact or signed-force event condition not satisfied');return
    x10=float(old[10,0]);snap,_,_=anchored_nodes(rr.x,pa,10,x10)
    reset=float(np.max(np.linalg.norm(snap-old,axis=1))*1e6)
    result,post,_,_,gap=solve_angle(pa,rr.x,10,x10,args.density,args.maxiter)
    jump=float(np.max(np.linalg.norm(post-old,axis=1))*1e6)
    cc=cone_audit(result.x,post,pa,10,args.density,args.mu,args.contact_tol_um)
    n10=cc['forces'].get(10,(0,0))[0];n11=cc['forces'].get(11,(0,0))[0]
    ok=bool(result.success and gap>=-args.gap_tol_um and reset<=args.jump_tol_um and jump<=args.jump_tol_um and n10>0 and cc['residual']<=args.residual_tol)
    print(f'TRANSFER 11->10 reset={reset:.6g}um jump={jump:.6g}um N10={n10*1e6:+.3f}uN N11={n11*1e6:+.3f}uN cone={cc["residual"]:.3e} candidate={ok}',flush=True)
    rows=[]
    def log(a,p,nodes,cone,gap,accepted,phase,jump=float('nan')):
        gs=(nodes[:,1]-p.thickness_m/2)*1e6
        rows.append(dict(phase=phase,angle_deg=float(a),anchor=10,contact_nodes=';'.join(map(str,cone['active'])),
             node9_gap_um=float(gs[9]),node10_gap_um=float(gs[10]),node11_gap_um=float(gs[11]),
             node12_gap_um=float(gs[12]),min_gap_um=float(gap),
             N10_uN=float(cone['forces'].get(10,(0,0))[0]*1e6),
             N11_uN=float(cone['forces'].get(11,(0,0))[0]*1e6),cone_residual=float(cone['residual']),
             node10_x_mm=float(nodes[10,0]*1e3),node11_x_mm=float(nodes[11,0]*1e3),
             jump_um=float(jump),accepted=bool(accepted),physics_certified=False))
    log(angle,pa,post,cc,gap,ok,'transfer',jump)
    if ok:
        theta=result.x.copy()
        for a in np.arange(np.ceil(angle/args.step_deg)*args.step_deg,args.end_deg+1e-8,args.step_deg):
            if a<=angle:continue
            pp=replace(pbase,magnet_angle_rad=np.deg2rad(float(a)))
            result,nodes,_,_,mingap=solve_angle(pp,theta,10,x10,args.density,args.maxiter)

            cone=cone_audit(result.x,nodes,pp,10,args.density,args.mu,args.contact_tol_um)

            if 378.0 <= a <= 379.0:
                gaps = (nodes[:,1] - pp.thickness_m/2)*1e6
                near = [
                    j for j in range(pp.segments+1)
                    if j != 10 and gaps[j] <= args.contact_tol_um
                ]

                signed, signed_res = signed_forces(
                    result.x, nodes, pp, 10, near, args.density
                )

                print("\n=== NODE 10 CONTACT DIAGNOSTIC ===")
                print(f"Angle: {a:.3f} degrees")
                print("Near-floor contacts:", near)

                for j, gap in enumerate(gaps):
                    print(f"Node {j:2d}: {gap:+.6f} um")

                print(f"Signed N10: {signed[1]*1e6:+.6f} uN")

                for j, force in zip(near, signed[2:]):
                    print(f"Signed N{j}: {force*1e6:+.6f} uN")

                print(f"Signed residual: {signed_res:.6e}")
                print(f"Cone residual: {cone['residual']:.6e}")
                print("==================================\n")

            n10=float(cone['forces'].get(10,(0,0))[0]);g11=float((nodes[11,1]-pp.thickness_m/2)*1e6)
            accepted=bool(result.success and mingap>=-args.gap_tol_um and n10>0 and cone['residual']<=args.residual_tol)
            print(f'{a:7.3f} deg node11 gap={g11:+.4f}um N10={n10*1e6:+.3f}uN cone={cone["residual"]:.3e} candidate={accepted}',flush=True)
            log(a,pp,nodes,cone,mingap,accepted,'node10_branch')
            if not accepted:
                print('STOP: node10-supported mode failed acceptance screen');break
            theta=result.x.copy()
    else:print('STOP: transfer rejected')
    out=Path(__file__).resolve().parent.parent/'results';out.mkdir(exist_ok=True,parents=True)
    path=out/'v18_node11_to10_trial.csv'
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print('SAVED:',path)
    print('LIMITATION: prescribed node10 sticking mode, fitted reactions, no coupled contact dynamics, no rolling certification.')

if __name__=='__main__':main()
