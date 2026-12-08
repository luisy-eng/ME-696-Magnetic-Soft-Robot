"""Read v0.20 exported node geometry. Report and plot *available* interval only.
Not physical rolling and not 90-to-450 displacement unless entire path is exported.
"""
import argparse,csv
from pathlib import Path
import numpy as np

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--input',default='results/v20_geometry_states.csv')
    ap.add_argument('--output',default='results/v20_geometry_summary.png')
    ap.add_argument('--sample-shapes',type=int,default=7)
    a=ap.parse_args()
    with open(a.input,newline='') as f: rows=list(csv.DictReader(f))
    accepted=sorted((r for r in rows if r['accepted'].lower()=='true'), key=lambda r:float(r['angle_deg']))
    if not accepted:raise SystemExit('No accepted states to analyze.')
    deg=np.array([float(r['angle_deg']) for r in accepted]); com=np.array([[float(r['com_x_mm']),float(r['com_z_mm'])] for r in accepted])
    dx=com[-1,0]-com[0,0]; dz=com[-1,1]-com[0,1]
    print(f'Available interval: {deg[0]:.6f}–{deg[-1]:.6f} degrees; {len(accepted)} accepted states')
    print(f'COM displacement in available interval: delta_x={dx:+.6f} mm; delta_z={dz:+.6f} mm')
    print(f'Full 90–450 displacement available: {deg[0]<=90+1e-4 and deg[-1]>=450-1e-4}')
    if deg[0]>90.0001:print('WARNING: missing first part of rotation; do NOT report the above as net full-cycle locomotion.')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(9,5))
    ax.plot(deg,com[:,0]-com[0,0],marker='.',label='COM X relative to first recorded state (mm)')
    ax.plot(deg,com[:,1]-com[0,1],marker='.',label='COM Z relative to first recorded state (mm)')
    for r in accepted:
        if r['phase']=='transfer':ax.axvline(float(r['angle_deg']),alpha=.15)
    ax.set(xlabel='Magnet orientation (degrees)',ylabel='Displacement (mm)',title='ME696 v0.20: conditional geometry interval (not measured rolling)')
    ax.grid(True,alpha=.3);ax.legend();fig.tight_layout();Path(a.output).parent.mkdir(parents=True,exist_ok=True);fig.savefig(a.output,dpi=180);plt.close(fig)
    shapeout=Path(a.output).with_name('v20_sample_shapes.png')
    fig,ax=plt.subplots(figsize=(9,5)); indices=np.unique(np.linspace(0,len(accepted)-1,max(2,a.sample_shapes),dtype=int))
    for i in indices:
        r=accepted[i];xs=[float(r[f'x{j}_mm']) for j in range(13)];zs=[float(r[f'z{j}_mm']) for j in range(13)]
        ax.plot(xs,zs,label=f'{float(r["angle_deg"]):.2f}°')
    ax.axhline(0.185/2,linestyle='--',alpha=.5,label='centerline floor level (mm)')
    ax.set(xlabel='World X (mm)',ylabel='World Z (mm)',title='ME696 v0.20: sampled centerlines (not validated)')
    ax.set_aspect('equal',adjustable='datalim');ax.legend(fontsize=8);fig.tight_layout();fig.savefig(shapeout,dpi=180);plt.close(fig)
    print('SAVED:',a.output,'and',shapeout)
if __name__=='__main__':main()
