import numpy as np
from hu_obstacle_jump_v25 import ObstacleJump
m=ObstacleJump();m.left=0.;q=np.r_[-.005,.003,np.zeros(12)];v=np.zeros(m.nd)
sd,n=m.distance(np.array([[-.001,.001],[.0005,.003],[.0005,.0018]]));assert np.allclose(sd,[.001,.00115,-.00005]);assert np.allclose(n,[[-1,0],[0,1],[0,1]])
assert np.allclose(m.obstacle(q,v)[0],0)
q[0]=-.001;q[1]=.001;Q,dep,gap=m.obstacle(q,v);assert dep>0 and gap<0 and np.linalg.norm(Q)>0
assert np.allclose(m.magnetic_energy_force(q,None)[1],0)
print('PASS rectangle signed distance, contact reaction, clearance, field shutoff')
