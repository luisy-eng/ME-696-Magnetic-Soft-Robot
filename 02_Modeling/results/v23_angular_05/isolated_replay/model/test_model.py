"""Numerical sanity tests, NOT comparison to experimental measurements."""
from dataclasses import replace
import numpy as np
from magnetic_strip import Parameters, energy, solve, applied_field, dipole_field_xz

def check():
    p=Parameters(segments=12)
    base=solve(replace(p,magnetization_a_m=0),'uniform')
    assert abs(base['max_tip_deflection_mm'])<1e-8,base
    assert np.allclose(base['theta_rad'],0,atol=1e-8)
    print('PASS: zero magnetization gives straight clamped strip')

    u=np.array([[0.001,0.001],[0.002,-0.001]])
    F=applied_field(u,p,'uniform')
    assert np.allclose(F[0],F[1])
    print('PASS: baseline uniform field independent of spatial point')

    F=dipole_field_xz(np.array([[0.,0.],[1.e-3,0.]]),p)
    assert np.isfinite(F).all()
    print('PASS: dipole field finite in test geometry')

    zero=np.zeros(p.segments-1)
    ez=energy(zero,p,'uniform')
    assert np.isfinite(ez)
    out=solve(p,'uniform')
    assert np.isfinite(out['energy_j'])
    assert out['energy_j']<=ez+1e-12,(ez,out['energy_j'])
    print('PASS: optimized energy <= initial straight energy')

    # Numerical finite-difference self-consistency test on an angular perturbation.
    perturb=zero.copy();perturb[3]=0.12
    d=1e-5;e1=perturb.copy();e2=perturb.copy();e1[3]+=d;e2[3]-=d
    deriv=(energy(e1,p,'uniform')-energy(e2,p,'uniform'))/(2*d)
    assert np.isfinite(deriv)
    print('PASS: finite-difference energy derivative finite:',deriv)

    for n in [12,20,28]:
        sol=solve(replace(p,segments=n),'uniform')
        print('MESH:',n,'segments, tip z (mm):',round(sol['max_tip_deflection_mm'],5),'converged:',sol['success'])
    print('NOTE: mesh results must be reviewed for quantitative convergence; no acceptance implied')

if __name__=='__main__':check()
