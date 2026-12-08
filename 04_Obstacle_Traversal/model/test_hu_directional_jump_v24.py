import numpy as np
from hu_directional_jump_v24 import Directional
m=Directional(12)
q=np.r_[0.,.001,np.linspace(-.4,.4,12)]; a=m.commanded_angle(0,'rapid_switch'); u,Q,_=m.magnetic_energy_force(q,a)
for i in range(m.nd):
    d=np.zeros(m.nd); d[i]=1e-6
    fd=(m.magnetic_energy_force(q+d,a)[0]-m.magnetic_energy_force(q-d,a)[0])/2e-6
    assert abs(fd+Q[i])<1e-12
assert np.all(Q[:2]==0)
assert abs(m.p.mass*1e6-1.909755)<1e-8
assert np.isclose(np.rad2deg(m.commanded_angle(0,'no_switch')-a),162)
assert np.isclose(m.magnetic_energy_force(np.r_[0.,0.,np.zeros(12)],a)[0],0,atol=1e-15)
print('PASS: magnetic energy gradient, zero uniform-field translation force, mass, 162-degree switch, flat harmonic net moment')
