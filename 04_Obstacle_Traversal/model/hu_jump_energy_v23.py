"""Hu et al. 2018 SI S4.3, S4.7, S4.9; conditional on measured shape."""
import argparse,json,csv
from pathlib import Path
import numpy as np
from scipy.interpolate import UnivariateSpline
from scipy.integrate import trapezoid
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1]
REF=ROOT/'reference/v23_hu'
L=3.7e-3; w=1.5e-3; h=185e-6; E=84500.; M=62000.; rho=1860.; g=9.81
A=w*h; I=w*h**3/12; mass=rho*A*L

def geometry(pixels,n=2001,smooth=8.):
    x,y=pixels.T; z=-y
    u=np.linspace(x[0],x[-1],n)
    f=UnivariateSpline(x,z,s=smooth,k=3)
    slope=f.derivative()(u); dsdu=np.sqrt(1+slope*slope)
    arc=np.r_[0,np.cumsum(np.diff(u)*(dsdu[1:]+dsdu[:-1])/2)]
    scale=L/arc[-1]; s=arc*scale
    theta=np.arctan(slope)
    curvature=f.derivative(2)(u)/(1+slope*slope)**1.5/scale
    return s,theta,curvature,(u-u[0])*scale,(f(u)-min(f(u)))*scale

def energy(s,theta,kappa,B):
    W=-M*B*A*trapezoid(np.cos(2*np.pi*s/L+theta),s)
    S=E*I/2*trapezoid(kappa*kappa,s)
    K=W-S
    return dict(B_mT=B*1e3,magnetic_work_nJ=W*1e9,bending_energy_nJ=S*1e9,available_energy_nJ=K*1e9,Hmax_mm=K/(mass*g)*1e3,ideal_vz_m_s=float(np.sqrt(2*K/mass)) if K>=0 else None)

def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,default=ROOT/'results/v23_reference');p.add_argument('--figures',type=Path,default=ROOT/'figures/v23_reference');p.add_argument('--smooth',type=float,default=8.);p.add_argument('--trace',type=Path,default=REF/'takeoff_pixels.csv');a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True);a.figures.mkdir(parents=True,exist_ok=True)
    xy=np.loadtxt(a.trace,delimiter=',',skiprows=1); s,t,k,x,z=geometry(xy,smooth=a.smooth); r=energy(s,t,k,.0189)
    bench=np.loadtxt(REF/'figure_s7a.csv',delimiter=',',skiprows=1); sweep=[energy(s,t,k,b/1000) for b in bench[:,0]]
    summary=dict(model='Hu S4.9 conditional straight jump; not directional or traversal',mass_mg=mass*1e6,EI_N_m2=E*I,trace='manual approximate last displayed ground-contact frame 827, supplementary video S5 (MOESM6); zero-based decoded index',smoothing=a.smooth,reference_case=r,shape_sensitivity=[dict(smoothing=q,**energy(*geometry(xy,smooth=q)[:3],.0189)) for q in [0,8,25]],fixed_shape_sweep=sweep)
    (a.out/'v23_summary.json').write_text(json.dumps(summary,indent=2)); np.savetxt(a.out/'v23_geometry.csv',np.c_[s,x,z,t,k],delimiter=',',header='s_m,x_m,z_m,theta_rad,kappa_per_m',comments='')
    fig,ax=plt.subplots(1,2,figsize=(11,4));ax[0].plot(x*1e3,z*1e3);ax[0].set_aspect('equal');ax[0].set(xlabel='x [mm]',ylabel='z [mm]',title='Approximate video-derived takeoff shape');ax[1].plot(bench[:,0],bench[:,1],'o',label='Fig S7a experiment (digitized approx.)');ax[1].plot(bench[:,0],bench[:,2],'s-',label='Fig S7a paper model (approx.)');ax[1].plot(bench[:,0],[v['Hmax_mm'] for v in sweep],'--',label='S4.9 fixed video shape sensitivity');ax[1].scatter([18.9],[r['Hmax_mm']],marker='x',s=90,label='Video-derived 18.9 mT');ax[1].axhline(1.85,ls=':',label='Obstacle height (not clearance)');ax[1].set(xlabel='B [mT]',ylabel='Hmax [mm]');ax[1].legend(fontsize=7);fig.tight_layout();fig.savefig(a.figures/'v23_energy.png',dpi=160);print(json.dumps(summary,indent=2));print('NOT A PREDICTED DIRECTIONAL TRAJECTORY OR TRAVERSAL')
if __name__=='__main__':main()
