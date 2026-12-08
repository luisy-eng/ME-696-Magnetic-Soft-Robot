"""ME696 obstacle preparation v0.2: local magnet-X offset versus strip height.
Not obstacle contact or traversal. Requires 02_Modeling/model on sys.path.
"""
import argparse,csv,json,sys
from pathlib import Path
from dataclasses import replace
import numpy as np
from scipy.optimize import minimize

def main():
 ap=argparse.ArgumentParser()
 ap.add_argument('--baseline',required=True)
 ap.add_argument('--model-dir',required=True)
 ap.add_argument('--out',required=True)
 ap.add_argument('--offsets-mm',type=float,nargs='+',default=[-2,-1,0,1,2])
 ap.add_argument('--angles',type=float,nargs='+',default=[130,150,170,180,190,200])
 ap.add_argument('--maxiter',type=int,default=600)
 args=ap.parse_args()
 sys.path.insert(0,str(Path(args.model_dir).resolve()))
 from magnetic_strip import Parameters
 from contact_equilibrium_v08 import anchored_nodes,total_energy,ENERGY_SCALE
 from scipy.optimize import minimize
 import pandas as pd
 data=pd.read_csv(args.baseline)
 out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
 n=12
 p=replace(Parameters(segments=n),young_pa=84500.,magnetization_a_m=62000.,magnet_z_m=-.04102)
 h=10*p.thickness_m
 rows=[]
 for a in args.angles:
  d=(data['angle_deg']-a).abs(); row=data.iloc[d.idxmin()]
  if abs(float(row.angle_deg)-a)>.01:raise ValueError(f'No baseline sample at {a}')
  nodes=np.array([[row[f'x{i}_mm'],row[f'z{i}_mm']] for i in range(n+1)],float)*.001
  th=np.unwrap(np.arctan2(np.diff(nodes[:,1]),np.diff(nodes[:,0])))
  anchor=int(row.anchor)
  ax=float(nodes[anchor,0]);
  for off in args.offsets_mm:
   pa=replace(p,magnet_angle_rad=np.deg2rad(a),magnet_x_m=p.magnet_x_m+off/1000)
   def energy(t):
    pts,_,_=anchored_nodes(t,pa,anchor,ax)
    return ENERGY_SCALE*total_energy(t,pa,pts,1800.)
   def floor(t):
    pts,_,_=anchored_nodes(t,pa,anchor,ax)
    return (pts[:,1]-pa.thickness_m/2)*1000
   sols=[]
   for delta in (0.,.01,-.01):
    r=minimize(energy,th+delta,method='SLSQP',constraints=[{'type':'ineq','fun':floor}],options={'maxiter':args.maxiter,'ftol':2e-9})
    pts,_,_=anchored_nodes(r.x,pa,anchor,ax)
    gap=float(np.min((pts[:,1]-pa.thickness_m/2))*1e6)
    sols.append((not(r.success and gap>=-.05),r.fun,r,pts,gap))
   _,_,r,pts,gap=min(sols,key=lambda t:(t[0],t[1]))
   top=(np.max(pts[:,1])+pa.thickness_m/2)*1000
   success=bool(r.success and gap>=-.05)
   rows.append({'angle_deg':a,'magnet_dx_mm':off,'anchor':anchor,'max_top_mm':top,'height_threshold_mm':h*1000,'above_threshold':bool(top>=h*1000 and success),'solver_success':success,'min_floor_gap_um':gap,'energy_nJ':r.fun/ENERGY_SCALE*1e9})
   print(f'angle={a:.1f} magnet_dx={off:+.2f}mm solved={success} top={top:.4f}mm >=1.85={top>=h*1000 and success}',flush=True)
 with (out/'v02_offset_height_sweep.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 feasible=[r for r in rows if r['above_threshold']]
 summary={'model_type':'fixed material anchor, constrained quasi-static equilibria, magnet X-offset screening; NOT obstacle-aware contact', 'n_solved':sum(r['solver_success'] for r in rows),'n_tested':len(rows),'threshold_mm':h*1000,'highest_top_mm_solved':max((r['max_top_mm'] for r in rows if r['solver_success']),default=None),'above_threshold_configurations':len(feasible),'traversal_demonstrated':False, 'warning':'Even top height above threshold does NOT demonstrate passage, wall clearance, supported step contact, or physically realizable contact transfer.'}
 (out/'v02_offset_height_summary.json').write_text(json.dumps(summary,indent=2))
 try:
  import matplotlib;matplotlib.use('Agg')
  import matplotlib.pyplot as plt
  fig,ax=plt.subplots(figsize=(8,5))
  for off in args.offsets_mm:
   z=[r for r in rows if r['magnet_dx_mm']==off and r['solver_success']]
   ax.plot([r['angle_deg'] for r in z],[r['max_top_mm'] for r in z],marker='o',label=f'offset {off:+g} mm')
  ax.axhline(h*1000,color='black',ls='--',label='10t threshold')
  ax.set(xlabel='Magnet angle [deg]',ylabel='Maximum estimated strip top [mm]',title='Local magnet X-offset height screen (NOT obstacle traversal)')
  ax.legend(fontsize=8);fig.tight_layout();fig.savefig(out/'v02_offset_height_sweep.png',dpi=160);plt.close(fig)
 except Exception as e: print('Plot failed:',e)
 print('SUMMARY',json.dumps(summary,indent=2))
 print('SAVED',out)
if __name__=='__main__':main()
