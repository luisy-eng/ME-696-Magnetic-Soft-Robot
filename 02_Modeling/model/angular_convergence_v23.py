"""v0.23 independently reruns the full v0.21 early reconstruction at smaller angular steps.
The v0.20 tail remains identical, so this is an EARLY-PHASE step sensitivity test,
not independent full-cycle time-step convergence. Source scripts unmodified.
"""
from __future__ import annotations
import argparse,csv,shutil,subprocess,sys,math
from pathlib import Path
import numpy as np


def read_csv(path):
    with open(path,newline='') as f:return list(csv.DictReader(f))

def scan(rows):
    good=[r for r in rows if r.get('accepted','').lower() in ('true','1')]
    if not good:raise ValueError('no accepted states')
    angles=np.array([float(r['angle_deg']) for r in good])
    com=np.array([float(r['com_x_mm']) for r in good])
    if np.any(np.diff(angles)<-1e-8):raise ValueError('nonmonotone states')
    return good,angles,com

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--baseline',default='results/v21_full_cycle_geometry.csv')
    p.add_argument('--tail',default='results/v20_geometry_states.csv')
    p.add_argument('--step-deg',type=float,default=.5)
    p.add_argument('--output-dir',default='results/v23_angular_05')
    p.add_argument('--python',default=sys.executable)
    args=p.parse_args()
    if not (0<args.step_deg<1):p.error('Use an early step between 0 and 1 degree')
    base=Path(args.baseline).resolve();tail=Path(args.tail).resolve()
    if not base.is_file() or not tail.is_file():p.error('Missing baseline or tail CSV')
    project=Path(__file__).resolve().parent.parent
    script=project/'model'/'full_cycle_reconstruction_v21.py'
    if not script.exists():p.error('Expected original v0.21 solver in model/')
    out=Path(args.output_dir).resolve();out.mkdir(parents=True,exist_ok=True)
    scratch=out/'isolated_replay';mod=scratch/'model';res=scratch/'results'
    mod.mkdir(parents=True,exist_ok=True);res.mkdir(parents=True,exist_ok=True)
    for f in (project/'model').glob('*.py'):
        if f.resolve()!=(mod/f.name).resolve():shutil.copy2(f,mod/f.name)
    shutil.copy2(tail,res/'v20_geometry_states.csv')
    cmd=[args.python,str(mod/'full_cycle_reconstruction_v21.py'),'--tail-csv','results/v20_geometry_states.csv','--early-step-deg',str(args.step_deg)]
    log=out/'v23_angular_solver_log.txt'
    print('Running independent v0.21 early-stage solver in isolated folder:',scratch,flush=True)
    print('COMMAND:', ' '.join(cmd),flush=True)
    with log.open('w') as f:
        result=subprocess.run(cmd,cwd=scratch,stdout=f,stderr=subprocess.STDOUT,check=False)
    if result.returncode:
        print('SOLVER FAILED (no convergence claim). Exit:',result.returncode,flush=True)
        print('Last lines of isolated log:',flush=True)
        print('\n'.join(log.read_text().splitlines()[-25:]),flush=True)
        sys.exit(result.returncode)
    candidate=res/'v21_full_cycle_geometry.csv'
    original,a0,x0=scan(read_csv(base));replay,a1,x1=scan(read_csv(candidate))
    # Comparing common angles in the re-solved early interval, not interpolating shape into new equilibrium.
    end=min(326.,a0[-1],a1[-1]);mask=(a0<=end+1e-9)
    compare=[]
    for ang,xx in zip(a0[mask],x0[mask]):
        yy=np.interp(ang,a1,x1)
        compare.append(dict(angle_deg=ang,reference_com_x_mm=xx,resolved_com_x_mm=yy,
                            com_difference_um=(yy-xx)*1000))
    with (out/'v23_angular_comparison.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(compare[0]));w.writeheader();w.writerows(compare)
    difference=np.array([r['com_difference_um'] for r in compare])
    enddelta=(x1[-1]-x1[0])-(x0[-1]-x0[0])
    report={
        'early_step_deg':args.step_deg,
        'baseline_geometry_states':len(original),'rerun_geometry_states':len(replay),
        'baseline_delta_com_x_mm':float(x0[-1]-x0[0]),
        'rerun_delta_com_x_mm':float(x1[-1]-x1[0]),
        'full_cycle_delta_difference_mm':float(enddelta),
        'early_phase_max_abs_com_x_difference_um':float(np.max(np.abs(difference))),
        'early_phase_rms_com_x_difference_um':float(np.sqrt(np.mean(difference**2))),
        'fully_independent_tail':False,'full_cycle_mesh_converged':False}
    with (out/'v23_angular_summary.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['metric','value']);w.writerows(report.items())
    for k,v in report.items():print(f'{k}: {v}')
    print('SAVED:',out/'v23_angular_summary.csv',out/'v23_angular_comparison.csv')
    print('NOTE: early-phase step convergence only; later phases share original tail and step policies.')

if __name__=='__main__':main()
