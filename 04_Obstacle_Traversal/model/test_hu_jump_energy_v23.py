from hu_jump_energy_v23 import *
s=np.linspace(0,L,2001); r=energy(s,np.zeros_like(s),np.zeros_like(s),.0189); assert abs(r['magnetic_work_nJ'])<1e-8
r=energy(s,np.zeros_like(s),np.ones_like(s)*100,0); assert r['Hmax_mm']<0
xy=np.loadtxt(REF/'takeoff_pixels.csv',delimiter=',',skiprows=1)
a=energy(*geometry(xy,n=2001)[:3],.0189);b=energy(*geometry(xy,n=4001)[:3],.0189);assert abs(a['Hmax_mm']-b['Hmax_mm'])<.001
assert abs(a['available_energy_nJ']-a['magnetic_work_nJ']+a['bending_energy_nJ'])<1e-8
print('PASS flat harmonic work, bending energy sign, energy balance, quadrature convergence')
