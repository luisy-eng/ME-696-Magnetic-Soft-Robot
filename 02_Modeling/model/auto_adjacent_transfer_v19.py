"""ME696 v0.19 automatic adjacent-node support-transfer *screen* (not rolling).

Replays v0.18 in memory, captures the fixed-node10 equilibrium at 378.5/379 deg,
then uses signed normal zero crossings to propose adjacent transfers 10->9->...
Assumes sticking at the chosen anchor and reconstructs frictional reactions afterward.
Does not simulate sliding, dynamics, friction complementarity or physical locomotion.
"""
from __future__ import annotations
import argparse, contextlib, csv, io, sys
from dataclasses import replace
from pathlib import Path
import numpy as np
from magnetic_strip import Parameters
from contact_equilibrium_v08 import solve_angle, anchored_nodes
from contact_transfer_v09 import signed_forces
from multicontact_friction_v11 import cone_audit
import node11_to10_transfer_v18 as v18


def reference_states(density, mu, maxiter):
    captured=[]
    old_solve=v18.solve_angle
    old_open=Path.open
    old_argv=sys.argv[:]
    def capture(p,theta,anchor,x,density_,iterations):
        result=old_solve(p,theta,anchor,x,density_,iterations)
        a=float(np.rad2deg(p.magnet_angle_rad))
        if anchor==10 and 378.5-1e-5<=a<=379+1e-5:
            captured.append(dict(angle=a,theta=result[0].x.copy(),nodes=result[1].copy(),
                                 anchor=anchor,x=float(x),success=bool(result[0].success),gap=float(result[4])))
        return result
    def safe_open(path,*a,**kw):
        if path.name=='v18_node11_to10_trial.csv' and a and 'w' in a[0]:
            return io.StringIO()
        return old_open(path,*a,**kw)
    try:
        v18.solve_angle=capture
        Path.open=safe_open
        sys.argv=['node11_to10_transfer_v18.py','--end-deg','379','--step-deg','0.5',
                  '--mu',str(mu),'--density',str(density),'--maxiter',str(maxiter)]
        with contextlib.redirect_stdout(io.StringIO()) as output:
            v18.main()
        print('REFERENCE v0.18 REPLAY (in memory; previous CSV preserved):')
        for line in output.getvalue().splitlines():
            if line.startswith(('EVENT bracket','TRANSFER 11','378.000','378.500','379.000','STOP:')):
                print('  '+line)
    finally:
        v18.solve_angle=old_solve
        Path.open=old_open
        sys.argv=old_argv
    lo=[r for r in captured if abs(r['angle']-378.5)<1e-5]
    hi=[r for r in captured if abs(r['angle']-379.)<1e-5]
    if not lo or not hi:
        raise RuntimeError('Could not capture v0.18 node10 branch at 378.5 and 379 deg')
    return lo[-1],hi[-1]


def signed_pair(state,p,density,old,new):
    f,r=signed_forces(state['theta'],state['nodes'],p,old,[new],density)
    return float(f[1]),float(f[2]),float(r)


def state_at(pbase, angle, theta, anchor, anchor_x, args):
    p=replace(pbase,magnet_angle_rad=np.deg2rad(float(angle)))
    rr,nodes,_,_,gap=solve_angle(p,theta,anchor,anchor_x,args.density,args.maxiter)
    return dict(angle=float(angle),theta=rr.x.copy(),nodes=nodes.copy(),anchor=anchor,
                x=anchor_x,success=bool(rr.success),gap=float(gap)),p


def attempt_transfer(lo, hi, pbase, args):
    old=int(lo['anchor']); new=old-1
    if new<0:return None,'No lower neighboring node'
    px=replace(pbase,magnet_angle_rad=np.deg2rad(lo['angle']))
    py=replace(pbase,magnet_angle_rad=np.deg2rad(hi['angle']))
    a,b,ra=signed_pair(lo,px,args.density,old,new)
    c,d,rb=signed_pair(hi,py,args.density,old,new)
    if not (a>0 and c<=0 and b>0 and d>0 and ra<=args.residual_tol and rb<=args.residual_tol):
        return None,f'No signed-force bracket: old N={a*1e6:.3f}, {c*1e6:.3f} uN'
    if abs((hi['nodes'][new,1]-py.thickness_m/2)*1e6)>args.contact_tol_um:
        return None,f'Node {new} is not at the floor on incoming branch'
    left,right=lo,hi
    for _ in range(22):
        if right['angle']-left['angle']<=args.bracket_tol_deg:break
        am=(left['angle']+right['angle'])/2
        mid,pm=state_at(pbase,am,left['theta'],old,lo['x'],args)
        if not mid['success'] or mid['gap'] < -args.gap_tol_um:
            return None,f'Old branch solve failed at {am:.6f} deg'
        sn,nn,sr=signed_pair(mid,pm,args.density,old,new)
        if sr>args.residual_tol:return None,f'Signed fit failed at {am:.6f} deg'
        if sn>0:left=mid
        else:right=mid
    ae=(left['angle']+right['angle'])/2
    incoming,pe=state_at(pbase,ae,left['theta'],old,lo['x'],args)
    no,nn,sr=signed_pair(incoming,pe,args.density,old,new)
    gnew=(incoming['nodes'][new,1]-pe.thickness_m/2)*1e6
    if not incoming['success'] or sr>args.residual_tol or abs(gnew)>args.contact_tol_um or nn<=0:
        return None,'Final incoming configuration is not suitable for transfer'
    newx=float(incoming['nodes'][new,0])
    snap,_,_=anchored_nodes(incoming['theta'],pe,new,newx)
    reset=float(np.max(np.linalg.norm(snap-incoming['nodes'],axis=1))*1e6)
    post,_=state_at(pbase,ae,incoming['theta'],new,newx,args)
    jump=float(np.max(np.linalg.norm(post['nodes']-incoming['nodes'],axis=1))*1e6)
    cc=cone_audit(post['theta'],post['nodes'],pe,new,args.density,args.mu,args.contact_tol_um)
    nnew=float(cc['forces'].get(new,(0.,0.))[0])
    good=bool(post['success'] and post['gap']>=-args.gap_tol_um and reset<=args.jump_tol_um and
              jump<=args.jump_tol_um and nnew>0 and cc['residual']<=args.residual_tol)
    print(f'EVENT {old}->{new} [{left["angle"]:.6f}, {right["angle"]:.6f}] '
          f'at {ae:.6f}° incoming signedN{old}={no*1e6:+.4f}uN '
          f'signedN{new}={nn*1e6:+.3f}uN signedres={sr:.2e}')
    print(f'TRANSFER {old}->{new} reset={reset:.6g}um jump={jump:.6g}um '
          f'N{new}={nnew*1e6:+.3f}uN cone={cc["residual"]:.3e} candidate={good}',flush=True)
    if not good:return None,'Transfer did not pass numerical screens'
    return dict(state=post,angle=ae,old=old,new=new,reset=reset,jump=jump,cc=cc),None


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--end-deg',type=float,default=390.)
    ap.add_argument('--step-deg',type=float,default=.5)
    ap.add_argument('--mu',type=float,default=.35)
    ap.add_argument('--density',type=float,default=1800.)
    ap.add_argument('--maxiter',type=int,default=1500)
    ap.add_argument('--residual-tol',type=float,default=.01)
    ap.add_argument('--gap-tol-um',type=float,default=.05)
    ap.add_argument('--contact-tol-um',type=float,default=.25)
    ap.add_argument('--jump-tol-um',type=float,default=1.)
    ap.add_argument('--bracket-tol-deg',type=float,default=.004)
    args=ap.parse_args()
    if args.end_deg<379 or args.step_deg<=0 or args.mu<=0:ap.error('end>=379, step>0, mu>0 required')
    pbase=replace(Parameters(segments=12),young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
    print('v0.19 AUTOMATIC ADJACENT TRANSFER SCREEN | NOT ROLLING',flush=True)
    lo,hi=reference_states(args.density,args.mu,args.maxiter)
    rows=[];events=[]
    def log(st,phase,cc=None,signed_old=np.nan,signed_new=np.nan,signed_res=np.nan,old=None,jump=np.nan):
        p=replace(pbase,magnet_angle_rad=np.deg2rad(st['angle']))
        gaps=(st['nodes'][:,1]-p.thickness_m/2)*1e6
        if cc is None:
            cc=cone_audit(st['theta'],st['nodes'],p,st['anchor'],args.density,args.mu,args.contact_tol_um)
        N=cc['forces'].get(st['anchor'],(0.,0.))[0]
        accepted=st['success'] and st['gap']>=-args.gap_tol_um and N>0 and cc['residual']<=args.residual_tol
        rows.append(dict(angle_deg=st['angle'],phase=phase,anchor=st['anchor'],previous_anchor=old,
                         near_floor_nodes=';'.join(str(i) for i,g in enumerate(gaps) if g<=args.contact_tol_um),
                         min_gap_um=st['gap'],anchor_normal_uN=N*1e6,cone_residual=cc['residual'],
                         signed_old_uN=signed_old*1e6,signed_new_uN=signed_new*1e6,signed_residual=signed_res,
                         jump_um=jump,anchor_x_mm=st['x']*1e3,accepted=bool(accepted),physics_certified=False))
        return bool(accepted)
    transfer,error=attempt_transfer(lo,hi,pbase,args)
    if transfer is None:
        print('STOP:',error)
        log(lo,'reference')
    else:
        st=transfer['state']
        log(st,'transfer',transfer['cc'],old=transfer['old'],jump=transfer['jump'])
        events.append(dict(angle_deg=st['angle'],old=transfer['old'],new=transfer['new'],jump_um=transfer['jump']))
        start=np.ceil(st['angle']/args.step_deg)*args.step_deg
        for angle in np.arange(start,args.end_deg+args.step_deg*.01,args.step_deg):
            if angle<=st['angle']:continue
            candidate,p=state_at(pbase,angle,st['theta'],st['anchor'],st['x'],args)
            cc=cone_audit(candidate['theta'],candidate['nodes'],p,candidate['anchor'],args.density,args.mu,args.contact_tol_um)
            near=[j for j in range(p.segments+1) if j!=candidate['anchor'] and
                  (candidate['nodes'][j,1]-p.thickness_m/2)*1e6<=args.contact_tol_um]
            if near:
                signed,sres=signed_forces(candidate['theta'],candidate['nodes'],p,candidate['anchor'],near,args.density)
                old_n=float(signed[1]);new_lookup=dict(zip(near,map(float,signed[2:])))
            else:
                old_n=float('nan');sres=float('nan');new_lookup={}
            N=cc['forces'].get(candidate['anchor'],(0,0))[0]
            good=log(candidate,'branch',cc,signed_old=old_n,signed_new=new_lookup.get(candidate['anchor']-1,np.nan),signed_res=sres)
            # A tiny constrained residual alone is not sufficient when a reliable signed fit is negative.
            if near and np.isfinite(old_n) and np.isfinite(sres) and sres<=args.residual_tol and old_n < -1e-9:
                good=False
                rows[-1]['accepted']=False
            print(f'{angle:7.3f}° anchor={candidate["anchor"]} N={N*1e6:+.3f}uN '
                  f'near={near} signedN={old_n*1e6:+.3f}uN cone={cc["residual"]:.3e} candidate={good}',flush=True)
            if good:
                st=candidate
                continue
            # Only a supported adjacent contact with negative signed old reaction can trigger transfer.
            neighbor=st['anchor']-1
            if neighbor not in near or not np.isfinite(old_n) or old_n>=0 or new_lookup.get(neighbor,0)<=0:
                print('STOP: no mechanically screened adjacent release; inspect contact/solver state')
                break
            transfer,error=attempt_transfer(st,candidate,pbase,args)
            if transfer is None:
                print('STOP: transfer screen failed:',error)
                break
            st=transfer['state']
            log(st,'transfer',transfer['cc'],old=transfer['old'],jump=transfer['jump'])
            events.append(dict(angle_deg=st['angle'],old=transfer['old'],new=transfer['new'],jump_um=transfer['jump']))
            # Re-solve the requested step at the newly supported anchor.
            candidate,p=state_at(pbase,angle,st['theta'],st['anchor'],st['x'],args)
            cc=cone_audit(candidate['theta'],candidate['nodes'],p,candidate['anchor'],args.density,args.mu,args.contact_tol_um)
            if not log(candidate,'branch_after_transfer',cc):
                print('STOP: post-transfer continuation failed at',angle)
                break
            print(f'{angle:7.3f}° post-transfer anchor={candidate["anchor"]} cone={cc["residual"]:.3e}',flush=True)
            st=candidate
    out=Path(__file__).resolve().parent.parent/'results';out.mkdir(parents=True,exist_ok=True)
    if rows:
        with (out/'v19_auto_transfer_states.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
    if events:
        with (out/'v19_auto_transfer_events.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=events[0].keys());w.writeheader();w.writerows(events)
    print('SAVED v19 state/event CSVs | Accepted events:',len(events),flush=True)
    print('LIMITATION: fixed-anchor quasi-static equilibria, post-fit Coulomb cones; NOT physical rolling.')

if __name__=='__main__':main()
