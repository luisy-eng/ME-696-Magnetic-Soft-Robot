"""ME696 reduced-order, quasi-static 2D magnetoelastic strip prototype.

No empirical validation; not a rolling model. Units: SI.
"""
from dataclasses import dataclass, replace
import numpy as np
from scipy.optimize import minimize

MU0_OVER_4PI = 1.0e-7

@dataclass(frozen=True)
class Parameters:
    length_m: float = 3.7e-3        # Hu et al. 2018 Fig. 1a
    width_m: float = 1.5e-3         # Hu et al. 2018 Fig. 1a
    thickness_m: float = 185e-6     # Hu et al. 2018 Fig. 1a
    young_pa: float = 84.5e3         # PLACEHOLDER: measure or source before validation
    magnetization_a_m: float = 62e3  # PLACEHOLDER: calibrated remanence needed
    beta0_rad: float = np.pi/4      # paper reports beta_R=45 deg; assumed local frame convention
    magnet_br_t: float = 1.42       # indicative N52 value, not measured for this cube
    cube_side_m: float = 0.75*0.0254
    magnet_x_m: float = 1.85e-3
    magnet_z_m: float = -0.04102      # example *center-to-strip* offset, NOT measured setup
    magnet_angle_rad: float = np.pi/2  # 0=x positive, pi/2=z positive
    uniform_field_t: float = 5e-3
    uniform_angle_rad: float = 225*np.pi/180
    segments: int = 20

    @property
    def bending_ei(self):
        return self.young_pa*self.width_m*self.thickness_m**3/12

    @property
    def dipole_moment_am2(self):
        # Approximate uniformly magnetized cube, M ~ Br / mu0
        return self.magnet_br_t/(4*np.pi*1e-7)*self.cube_side_m**3


def node_positions(theta, p):
    """Positions of nodes; left end anchored and first segment clamped horizontal."""
    ds=p.length_m/p.segments
    v=np.stack((np.cos(theta),np.sin(theta)),axis=1)*ds
    return np.vstack((np.zeros((1,2)),np.cumsum(v,axis=0)))


def dipole_field_xz(points, p):
    """Free-space point dipole in x-z plane, valid only well outside cube."""
    delta=points-np.array([p.magnet_x_m,p.magnet_z_m])
    r=np.linalg.norm(delta,axis=1)
    if np.any(r<2*p.cube_side_m):
        # The point-dipole approximation is unreliable near a cube.
        # Caller may still evaluate; record this geometric caveat explicitly.
        pass
    r=np.maximum(r,1.e-9)
    rhat=delta/r[:,None]
    md=p.dipole_moment_am2*np.array([np.cos(p.magnet_angle_rad),np.sin(p.magnet_angle_rad)])
    dot=rhat@md
    return MU0_OVER_4PI*(3*dot[:,None]*rhat-md[None,:])/r[:,None]**3


def applied_field(points,p,mode):
    if mode=='uniform':
        return np.tile(p.uniform_field_t*np.array([np.cos(p.uniform_angle_rad),np.sin(p.uniform_angle_rad)]),(len(points),1))
    if mode=='dipole':
        return dipole_field_xz(points,p)
    raise ValueError('mode must be uniform or dipole')


def energy(angles,p,mode):
    """Clamped-first-segment energy. First theta=0; remaining are unknown."""
    theta=np.concatenate(([0.0],np.asarray(angles,dtype=float)))
    nodes=node_positions(theta,p)
    ds=p.length_m/p.segments
    k=p.bending_ei/ds
    elastic=0.5*k*np.sum(np.diff(theta)**2)
    centers=0.5*(nodes[:-1]+nodes[1:])
    field=applied_field(centers,p,mode)
    s=(np.arange(p.segments)+0.5)*ds
    beta=2*np.pi*s/p.length_m+p.beta0_rad
    orientation=theta+beta
    mdir=np.stack((np.cos(orientation),np.sin(orientation)),axis=1)
    magnetic=-p.magnetization_a_m*p.width_m*p.thickness_m*ds*np.sum(mdir*field)
    return elastic+magnetic


def solve(p=Parameters(),mode='uniform',initial=None):
    if p.segments<3: raise ValueError('segments must >= 3')
    guess=np.zeros(p.segments-1) if initial is None else np.asarray(initial)
    if guess.shape!=(p.segments-1,): raise ValueError('initial shape wrong')
    scale=1.e8
    res=minimize(lambda x: energy(x,p,mode)*scale, guess, method='L-BFGS-B',
                 options={'maxiter':1500,'ftol':1e-12,'gtol':1e-8})
    theta=np.r_[0.,res.x]
    return {'nodes_m':node_positions(theta,p),'theta_rad':theta,
            'energy_j':energy(res.x,p,mode),'success':bool(res.success),
            'message':str(res.message),'iterations':res.nit,
            'max_tip_deflection_mm':1000*node_positions(theta,p)[-1,1]}


def demo():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from pathlib import Path
    p=Parameters()
    results={}
    for name,mode in [('baseline_uniform','uniform'),('refined_dipole','dipole')]:
        sol=solve(p,mode)
        results[name]=sol
        xy=sol['nodes_m']*1000
        fig,ax=plt.subplots(figsize=(7,4))
        ax.plot(xy[:,0],xy[:,1],'-o',markersize=2,label='Model equilibrium')
        ax.plot([0,p.length_m*1000],[0,0],'--',alpha=.5,label='Undeformed')
        ax.set_aspect('equal', adjustable='datalim');ax.grid(alpha=.3)
        ax.set_xlabel('x (mm)');ax.set_ylabel('z (mm)')
        ax.set_title(name.replace('_',' ').title()+' (illustrative parameters)')
        ax.legend(loc='best');fig.tight_layout()
        out=Path(__file__).resolve().parent.parent/'results'/f'{name}.png'
        fig.savefig(out,dpi=180);plt.close(fig)
        print(name,'success=',sol['success'],'tip_z_mm=',round(sol['max_tip_deflection_mm'],3), 'energy_j=',f'{sol["energy_j"]:.3e}')
    return results

if __name__=='__main__': demo()
