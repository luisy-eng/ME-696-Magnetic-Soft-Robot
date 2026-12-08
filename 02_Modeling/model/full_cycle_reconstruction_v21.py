"""ME696 v0.21: stitch candidate 90-450 degree centerlines without modifying physical equations.

This is a conditional sequence of fixed anchors and an ASSUMED slip mode, NOT a
validated full-cycle rolling solution. Existing v0.20 CSV is an independent tail.
"""
from __future__ import annotations
import argparse, csv, contextlib, io
from dataclasses import replace
from pathlib import Path
import numpy as np
from magnetic_strip import Parameters
import multi_event_contact_v13 as v13
from sliding_trial_v15 import solve_mode
from node0_release_v16 import signed_sliding
from contact_equilibrium_v08 import anchored_nodes, solve_angle
from multicontact_friction_v11 import cone_audit
from contact_transfer_v09 import signed_forces
from trajectory_geometry_export_v20 import state_at, attempt_transfer


def geometry_record(angle, phase, anchor, nodes, p, accepted=True, source='', note=''):
    nd=np.asarray(nodes,float)
    com=np.mean((nd[:-1]+nd[1:])/2,axis=0)
    gaps=(nd[:,1]-p.thickness_m/2)*1e6
    record=dict(angle_deg=float(angle),phase=phase,anchor=int(anchor),accepted=bool(accepted),
        source=source,note=note,com_x_mm=float(com[0]*1e3),com_z_mm=float(com[1]*1e3),
        min_gap_um=float(min(gaps)),max_height_mm=float(max(nd[:,1])*1e3),
        anchor_x_mm=float(nd[int(anchor),0]*1e3))
    for j in range(len(nd)):
        record[f'x{j}_mm']=float(nd[j,0]*1e3)
        record[f'z{j}_mm']=float(nd[j,1]*1e3)
    return record


def save_csv(path, records):
    if not records:return
    fields=list(records[0])
    with path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore')
        writer.writeheader();writer.writerows(records)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--tail-csv',default='results/v20_geometry_states.csv')
    ap.add_argument('--end-deg',type=float,default=450.)
    ap.add_argument('--early-step-deg',type=float,default=1.)
    ap.add_argument('--mu',type=float,default=.35)
    ap.add_argument('--density',type=float,default=1800.)
    ap.add_argument('--maxiter',type=int,default=1500)
    ap.add_argument('--residual-tol',type=float,default=.01)
    ap.add_argument('--gap-tol-um',type=float,default=.05)
    ap.add_argument('--contact-tol-um',type=float,default=.25)
    ap.add_argument('--jump-tol-um',type=float,default=1.)
    ap.add_argument('--bracket-tol-deg',type=float,default=.004)
    args=ap.parse_args()
    if args.end_deg!=450 or args.early_step_deg<=0 or args.mu!=.35 or args.density!=1800.:
        ap.error('Reference reconstruction requires end=450, mu=0.35, density=1800; parameter sweeps need separate full re-solves')
    p=replace(Parameters(segments=12),young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
    out=Path(__file__).resolve().parent.parent/'results';out.mkdir(exist_ok=True,parents=True)
    records=[];boundaries=[]
    def add(a,phase,anchor,nodes,source, note=''):
        records.append(geometry_record(a,phase,anchor,nodes,p,source=source,note=note))

    # Run the v0.13 equilibrium path directly, capturing only states actually
    # committed by the original code (state_row called on accepted branches).
    saved_row=v13.state_row;saved_save=v13.save
    latest={}
    def capture_row(s,phase):
        if phase in ('branch','post_event'):
            add(s['angle'],phase,s['anchor'],s['nodes'],'v13')
            if abs(s['angle']-326.)<1e-8 and s['anchor']==0:latest['s']=s
        return saved_row(s,phase)
    v13.state_row=capture_row
    v13.save=lambda *_:None
    va=argparse.Namespace(segments=12,start_deg=90.,end_deg=326.,step_deg=args.early_step_deg,
        print_every_deg=100.,density=args.density,mu=args.mu,maxiter=args.maxiter,
        gap_tol_um=args.gap_tol_um,contact_tol_um=args.contact_tol_um,transfer_gap_tol_um=.05,
        jump_tol_um=args.jump_tol_um,cone_residual_tol=args.residual_tol,
        signed_residual_tol=args.residual_tol,normal_tol_n=1e-12,
        release_normal_tol_uN=1.,signed_normal_tolerance_uN=.05,
        angle_tol_deg=.005,max_bisect=18)
    print('STAGE 1: v0.13 accepted branches, 90-326 degrees',flush=True)
    try:
        with contextlib.redirect_stdout(io.StringIO()) as log:
            v13.run(va)
    finally:
        v13.state_row=saved_row;v13.save=saved_save
    if 's' not in latest:raise RuntimeError('v0.13 failed to provide accepted node-0 state at 326°: '+log.getvalue()[-1200:])
    initial=latest['s']
    print('  records:',len(records),'first=',records[0]['angle_deg'],'last=',records[-1]['angle_deg'],flush=True)

    # Reproduce v0.16 sliding steps and event localization, starting from the
    # exact captured 326° state. Only physical-mode screens are used to accept.
    print('STAGE 2: prescribed negative-X sliding and node-0 release',flush=True)
    q=np.r_[initial['theta'],initial['nodes'][0,0]/p.length_m]
    x12=float(initial['nodes'][12,0]);x0=float(initial['nodes'][0,0]);
    N=float(initial['cone']['forces'].get(0,(50e-6,0))[0]);lo=None;hi=None
    for angle in np.arange(326.5,340.01,.5):
        pa=replace(p,magnet_angle_rad=np.deg2rad(float(angle)))
        qnew,nodes,r,_=solve_mode(q,pa,x12,x0,N,args.mu,-1,args.density)
        f,sr=signed_sliding(qnew,pa,args.density,args.mu,-1)
        if not r['success'] or r['eq_gap_um']>args.gap_tol_um or r['min_gap_um'] < -args.gap_tol_um or sr>args.residual_tol:
            raise RuntimeError(f'Sliding numerical screen failed at {angle:g}°')
        state=dict(angle=float(angle),q=qnew.copy(),nodes=nodes.copy(),N0=float(f[0]))
        if lo is not None and lo['N0']>0 and state['N0']<=0:
            hi=state;break
        if r['N0_uN']<=0 or r['N12_uN']<=0 or r['x0_shift_um']>=0:
            raise RuntimeError(f'Sliding mode inadmissible at {angle:g}°')
        add(angle,'sliding_0_12',12,nodes,'v16_slip',note='node0 slides negative X; node12 sticks')
        lo=state;q=qnew;x0=float(nodes[0,0]);N=max(float(r['N0_uN'])*1e-6,1e-12)
    if hi is None:raise RuntimeError('No signed N0 release bracket found')
    for _ in range(12):
        if hi['angle']-lo['angle']<args.bracket_tol_deg:break
        a=(lo['angle']+hi['angle'])/2
        pa=replace(p,magnet_angle_rad=np.deg2rad(a))
        qm,pm,rm,_=solve_mode(lo['q'],pa,x12,float(lo['nodes'][0,0]),max(lo['N0'],1e-12),args.mu,-1,args.density)
        fm,sr=signed_sliding(qm,pa,args.density,args.mu,-1)
        if not rm['success'] or sr>args.residual_tol:raise RuntimeError('Sliding event bracket failed')
        data=dict(angle=a,q=qm.copy(),nodes=pm.copy(),N0=float(fm[0]))
        if fm[0]>0:lo=data
        else:hi=data
    a=(lo['angle']+hi['angle'])/2
    pa=replace(p,magnet_angle_rad=np.deg2rad(a))
    qm,pm,rm,_=solve_mode(lo['q'],pa,x12,float(lo['nodes'][0,0]),max(lo['N0'],1e-12),args.mu,-1,args.density)
    newx=float(pm[12,0])
    result,post,_,_,gap=solve_angle(pa,qm[:12],12,newx,args.density,args.maxiter)
    jump=float(np.max(np.linalg.norm(post-pm,axis=1))*1e6)
    cc=cone_audit(result.x,post,pa,12,args.density,args.mu,args.contact_tol_um)
    if not(result.success and gap>=-args.gap_tol_um and jump<args.jump_tol_um and cc['residual']<=args.residual_tol and cc['forces'].get(12,(0,0))[0]>0):
        raise RuntimeError('Node0-to-node12 release trial failed')
    add(a,'node0_release',12,post,'v16')
    boundaries.append(dict(angle_deg=a,kind='sliding0_to_node12',jump_um=jump))
    print(f'  release at {a:.6f}°, jump={jump:.5f} µm',flush=True)

    # Deterministic adjacent support transfer from node12 through 11,10.
    st=dict(angle=a,theta=result.x.copy(),nodes=post.copy(),anchor=12,x=newx,success=True,gap=gap)
    for old,new,lower,upper in [(12,11,360.5,361.),(11,10,367.5,368.),(10,9,378.5,379.)]:
        print(f'STAGE: node {old} support to node {new}',flush=True)
        for ang in np.arange(np.ceil((st['angle']+1e-8)*2)/2,lower+1e-8,.5):
            if ang<=st['angle']:continue
            candidate,pa=state_at(p,ang,st['theta'],old,st['x'],args)
            cc=cone_audit(candidate['theta'],candidate['nodes'],pa,old,args.density,args.mu,args.contact_tol_um)
            Nold=cc['forces'].get(old,(0.,0.))[0]
            if not candidate['success'] or candidate['gap']< -args.gap_tol_um or cc['residual']>args.residual_tol or Nold<=0:
                raise RuntimeError(f'Node{old} branch rejected at {ang:.3f}°')
            st=candidate;add(ang,f'anchor_{old}',old,candidate['nodes'],f'fixed_anchor_{old}')
            if abs(ang-round(ang/5)*5)<1e-8:print(f'  {ang:.1f}° anchor={old}',flush=True)
        # The lower/upper interval must bracket old signed reaction crossing.
        if abs(st['angle']-lower)>1e-6:
            st,pa=state_at(p,lower,st['theta'],old,st['x'],args)
            add(lower,f'anchor_{old}',old,st['nodes'],'continuation')
        high,pa=state_at(p,upper,st['theta'],old,st['x'],args)
        ev,err=attempt_transfer(st,high,p,args)
        if ev is None:raise RuntimeError(f'Node {old}->{new} transfer failed: {err}')
        st=ev['state'];add(st['angle'],f'transfer_{old}_{new}',new,st['nodes'],'v21_auto')
        boundaries.append(dict(angle_deg=st['angle'],kind=f'{old}_to_{new}',jump_um=ev['jump']))
        print(f'  transfer at {st["angle"]:.6f}°, jump={ev["jump"]:.5f} µm',flush=True)

    # Strictly use the independent v0.20 tail to avoid silently re-solving or
    # duplicating the final stages. Verify seam at identical transfer angle.
    print('STAGE 6: join independent v0.20 geometry tail',flush=True)
    tail_path=Path(args.tail_csv)
    if not tail_path.is_file():raise FileNotFoundError(f'Expected v0.20 tail CSV: {tail_path}')
    with tail_path.open(newline='') as f:tail=list(csv.DictReader(f))
    if not tail:raise ValueError('v0.20 tail CSV empty')
    accepted=[r for r in tail if r.get('accepted','').lower()=='true']
    if abs(float(accepted[0]['angle_deg'])-st['angle'])>0.005:
        raise RuntimeError(f'Tail begins at {accepted[0]["angle_deg"]}°, but transfer ends {st["angle"]}°')
    n=len(st['nodes'])
    tailfirst=np.array([[float(accepted[0][f'x{j}_mm']),float(accepted[0][f'z{j}_mm'])] for j in range(n)])/1e3
    seam_um=float(np.max(np.linalg.norm(st['nodes']-tailfirst,axis=1))*1e6)
    print(f'  nodewise seam difference = {seam_um:.6f} µm',flush=True)
    if seam_um>args.jump_tol_um:raise RuntimeError('Tail seam exceeds jump tolerance; refuse to stitch')
    # Include later tail, discarding duplicate transfer event.
    for r in accepted[1:]:
        angle=float(r['angle_deg'])
        if angle>args.end_deg+1e-6:break
        nd=np.array([[float(r[f'x{j}_mm']),float(r[f'z{j}_mm'])] for j in range(n)])/1e3
        add(angle,'tail_'+r['phase'],int(r['anchor']),nd,'v20')
    records.sort(key=lambda r:r['angle_deg'])
    if not records or abs(records[0]['angle_deg']-90)>1e-6 or abs(records[-1]['angle_deg']-450)>1e-6:
        raise RuntimeError('Missing a full-cycle endpoint: no full-cycle displacement will be reported')
    angles=np.array([r['angle_deg'] for r in records]);dx=np.diff(angles)
    if np.any(dx<=0):raise RuntimeError('Duplicate/non-monotonic angles in final reconstruction')
    # 1° early + 0.5° near switching; a gap >1° means an unrecorded branch.
    if np.max(dx)>1.001:raise RuntimeError('Unrecorded angular interval greater than 1 degree')
    com0=records[0];com1=records[-1]
    netx=com1['com_x_mm']-com0['com_x_mm'];netz=com1['com_z_mm']-com0['com_z_mm']
    save_csv(out/'v21_full_cycle_geometry.csv',records)
    save_csv(out/'v21_early_events.csv',boundaries)
    summary=[dict(start_deg=90.,end_deg=450.,states=len(records),min_gap_um=min(r['min_gap_um'] for r in records),
        max_sample_angle_step_deg=float(np.max(dx)),tail_seam_um=seam_um,
        start_com_x_mm=com0['com_x_mm'],end_com_x_mm=com1['com_x_mm'],delta_com_x_mm=netx,
        delta_com_z_mm=netz,conditional_model=True,physics_certified=False,
        caveat='Prescribed sliding/sticking branches; no validated rolling dynamics')]
    save_csv(out/'v21_full_cycle_summary.csv',summary)
    print(f'GEOMETRY: {len(records)} states, 90°–450°; maximum sampled angle gap {max(dx):.3f}°')
    print(f'FULL-CYCLE CANDIDATE COM DELTA: X={netx:+.6f} mm; Z={netz:+.6f} mm')
    print('SAVED: results/v21_full_cycle_geometry.csv, v21_early_events.csv, v21_full_cycle_summary.csv')
    print('LIMITATION: conditional contact-mode history, NOT validated physical rolling.')

if __name__=='__main__':main()
