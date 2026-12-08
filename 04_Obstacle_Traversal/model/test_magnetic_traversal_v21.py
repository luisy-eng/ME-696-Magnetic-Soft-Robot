import numpy as np
from magnetic_traversal_v21 import Transport,rectangle,reference,H,W
m=Transport(12);p=m.p;q=m.initially_straight(z0=.004);q[0]=-.002;v=np.zeros(m.nd);nodes,c,j,_=m.configuration(q,v)
Q,ab,B,F=m.magnetic(q,v,.15,c,j);a,b=ab;G=np.array([[a,b],[b,-a]])
assert np.allclose(G,G.T) and abs(np.trace(G))<1e-14
assert np.allclose(Q[:2],F) and np.linalg.norm(ab)<=m.limit+1e-12
sd,n=rectangle(np.array([[-.001,H/2],[W/2,H+.001],[W/2,H/2],[W+.001,H/2]]))
assert np.allclose(sd[:2],.001) and sd[2]<0 and np.allclose(n[[0,1,3]],[[-1,0],[0,1],[1,0]])
assert np.linalg.norm(m.obstacle(q,v))==0
q[0]=W/2;q[1]=H+p.radius*.5;assert np.linalg.norm(m.obstacle(q,v))>0
q=m.initially_straight(z0=p.radius-p.mass*p.gravity/(p.kn*(2*p.n)));q[0]=-.0025-p.length/2
assert np.linalg.norm(m.rhs_transport(0,np.r_[q,np.zeros(m.nd)]))<1e-5
print('PASS Maxwell-compatible planar gradient, net magnetic force, obstacle SDF and contact, initial equilibrium')
