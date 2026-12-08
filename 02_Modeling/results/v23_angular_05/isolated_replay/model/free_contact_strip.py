"""ME696 grounded free-orientation strip, quasi-static reduced-order prototype.

No endpoint is clamped. The assembly may rotate/bend. The strip is assumed to
remain in contact with a horizontal rigid dish, enforced by shifting the entire
centerline vertically so its lowest node is thickness/2 above the dish.
Horizontal translation can be prescribed by x_offset_m; this version does NOT
predict rolling, dynamic slip, lift-off, or free translation. Geometry uses SI.

Caution: reference material constants and dipole geometry are not calibrated.
"""
from dataclasses import replace
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
from magnetic_strip import Parameters, applied_field


def grounded_geometry(theta, p, x_offset_m=0.0):
    """Return strip nodes with hard floor nonpenetration and at least one contact."""
    theta=np.asarray(theta,dtype=float)
    if theta.shape != (p.segments,):
        raise ValueError('Expected one absolute orientation per segment')
    ds=p.length_m/p.segments
    increments=ds*np.stack((np.cos(theta),np.sin(theta)),axis=1)
    nodes=np.vstack((np.zeros(2),np.cumsum(increments,axis=0)))
    nodes[:,0]+=x_offset_m
    nodes[:,1]+=p.thickness_m/2-np.min(nodes[:,1])
    return nodes


def free_energy(theta,p,mode='uniform',x_offset_m=0.0):
    """Planar strip bending + -integral M.B dV, under persistent floor contact.

    No clamped segment. The lowest centerline point is grounded; this assumes
    contact persists, and neglects gravity, friction, and separate normal forces.
    """
    theta=np.asarray(theta,dtype=float)
    nodes=grounded_geometry(theta,p,x_offset_m)
    ds=p.length_m/p.segments
    elastic=0.5*(p.bending_ei/ds)*np.sum(np.diff(theta)**2)
    centers=(nodes[1:]+nodes[:-1])/2
    B=applied_field(centers,p,mode)
    s=(np.arange(p.segments)+0.5)*ds
    beta=2*np.pi*s/p.length_m+p.beta0_rad
    magnet_dir=np.stack((np.cos(theta+beta),np.sin(theta+beta)),axis=1)
    magnetic=-p.magnetization_a_m*p.width_m*p.thickness_m*ds*np.sum(magnet_dir*B)
    return float(elastic+magnetic)


def solve_free(p=Parameters(),mode='uniform',x_offset_m=0.0,
               initial=None,starts=(-0.45,0.0,0.45)):
    """Multi-start local equilibrium at prescribed X reference.

    Returns the lowest energy among successful stationary solutions; does not
    claim a globally minimizing solution or calibrated physical prediction.
    """
    if p.segments<3: raise ValueError('segments must be >=3')
    if initial is not None:
        initials=[np.asarray(initial,dtype=float)]
    else:
        initials=[np.full(p.segments,a) for a in starts]
    best=None
    for guess in initials:
        if guess.shape!=(p.segments,): raise ValueError('bad initial orientation shape')
        res=minimize(lambda a: 1e8*free_energy(a,p,mode,x_offset_m),guess,
                     method='L-BFGS-B',options={'maxiter':1200,'ftol':2e-12,'gtol':1e-7})
        if best is None or (res.success and not best.success) or (res.success==best.success and res.fun<best.fun):
            best=res
    nodes=grounded_geometry(best.x,p,x_offset_m)
    return {'nodes_m':nodes,'theta_rad':best.x,'energy_j':free_energy(best.x,p,mode,x_offset_m),
            'success':bool(best.success),'message':str(best.message),'min_gap_m':float(np.min(nodes[:,1]-p.thickness_m/2)),
            'tip_z_mm':1000*nodes[-1,1], 'lowest_z_mm':1000*np.min(nodes[:,1])}


def make_plots():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    outdir=Path(__file__).resolve().parent.parent/'results'
    outdir.mkdir(parents=True,exist_ok=True)
    p=Parameters(segments=16)
    for label,mode in [('free_contact_uniform','uniform'),('free_contact_dipole','dipole')]:
        sol=solve_free(p,mode)
        xy=1000*sol['nodes_m']
        fig,ax=plt.subplots(figsize=(7,4))
        ax.plot(xy[:,0],xy[:,1],'-o',lw=2,ms=3,label='Ground-contact equilibrium')
        ax.axhline(0,color='black',linewidth=2,label='Acrylic dish (z = 0)')
        ax.axhline(1000*p.thickness_m/2,color='gray',linewidth=1,linestyle=':',label='Strip centerline floor')
        ax.set_aspect('equal',adjustable='datalim');ax.grid(alpha=.3)
        ax.set_xlabel('x (mm)');ax.set_ylabel('z (mm)')
        ax.set_title(label.replace('_',' ').title()+' (illustrative parameters)')
        ax.legend(fontsize=8);fig.tight_layout()
        fig.savefig(outdir/(label+'.png'),dpi=180)
        plt.close(fig)
        print(label,'solver_success=',sol['success'],'tip_z_mm=',round(sol['tip_z_mm'],3),'E_J=',f'{sol["energy_j"]:.3e}')

if __name__=='__main__': make_plots()
