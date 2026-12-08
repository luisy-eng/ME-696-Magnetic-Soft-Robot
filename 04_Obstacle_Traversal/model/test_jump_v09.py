"""Simple deterministic verification of energy and geometric collision screening."""
import importlib.util, math
from pathlib import Path
import numpy as np
spec=importlib.util.spec_from_file_location('jump',Path(__file__).with_name('jump_energy_ballistic_v09.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
p=m.parameters();offset,r=m.arc_offsets()
segment=np.linalg.norm(np.diff(offset,axis=0),axis=1)
assert abs(m.STEP_H/m.T-10)<1e-12
assert abs(segment.mean()-m.L/60)<2e-7 # chord vs arc
assert p['mass_kg']>0 and p['EI_N_m2']>0
assert m.pose_min_gap(np.array([[.0001,.0004],[.0002,.0004]]))<0
assert m.pose_min_gap(np.array([[.005,.005],[.006,.005]]))>0
B=p['dipole_axis_field_T'];args=(B,.2,.2,.15,.005,True,82)
checks=[]
for dt in (.0002,.0001,.00005,.00002):
 eb,tr,r,_=m.simulate(*args,dt=dt)
 checks.append(r['reaches_far_side_before_impact'])
assert all(checks),checks
_,_,r_slow,_=m.simulate(B,.2,.2,.15,1.8315,True,82)
assert not r_slow['reaches_far_side_before_impact']
print('PASS: dimensions, length, collision, conditional crossing under dt refinement, servo rate screen')
