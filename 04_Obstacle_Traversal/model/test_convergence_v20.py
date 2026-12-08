import numpy as np
from segmented_convergence_v20 import MeshStrip
from segmented_contact_equilibrium_v19 import ContactEquilibratedStrip
from _segmented_dynamics_v12_reference import Parameters
from segmented_magnetic_v13 import MagneticParameters
for n in (12,24,48,96):
    m=MeshStrip(n,1.);p=m.p;q=np.r_[0.,.001,np.zeros(n)]
    assert m.self_contacts(q)['max_overlap_m']==0
    assert np.isclose(p.mass,Parameters().mass)
    assert np.isclose(m.moment_abs*n,62000*p.width*p.thickness*p.length)
    assert np.isclose(p.hinge_k*p.link_length,p.EI)
    assert np.isclose(m.hardening*p.link_length**2,(p.length/12)**2)
    q[2:]=np.linspace(-.4,.4,n);d=np.random.default_rng(4).normal(size=n+2);d[:2]=0;eps=1e-7
    assert np.isclose((m.bending_energy(q+eps*d)-m.bending_energy(q-eps*d))/(2*eps),m.bending_gradient(q)@d,rtol=1e-5,atol=1e-12)
    print('PASS',n,'straight contact, mass, moment, EI, hardening scaling, gradient')
m=MeshStrip(12);old=ContactEquilibratedStrip(Parameters(kn=2000.,cn=.005,bending_damping=2e-11),MagneticParameters(), 'harmonic_minus90',1500.,.001)
for q in [np.r_[0.,.001,np.linspace(-1,1,12)],np.r_[0.,.001,np.linspace(-3,3,12)]]:
    a=m.self_contacts(q);b=old.self_contacts(q)
    assert np.isclose(a['potential_J'],b['potential_J'],atol=1e-15)
    assert np.allclose(a['Q'],b['Q'],atol=1e-10)
print('PASS 12-link contact parity')
