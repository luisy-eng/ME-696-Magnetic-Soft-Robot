"""Physics and regression checks; these are NOT experimental validation."""
import unittest
import numpy as np
from simulator.models.n52_inertial import (
    Parameters, CUBE_SIDE_M, N52_BR_T, MU0,
    cube_field_gradient, dynamic_step, geometry, solve_n52_inertial,
)
from web3d.server import calculate, read_parameters


class N52InertialTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.default=calculate({'study_mode':'physical_obstacle','duration_s':2,'turn_deg':360})

    def test_finite_cube_far_field_agrees_with_dipole(self):
        ang=37.;r=np.array([[0.,0.,.12],[.012,0.,.12]])
        B,G=cube_field_gradient(r,(0,0,0),ang)
        m=(N52_BR_T/MU0)*CUBE_SIDE_M**3*np.array([np.sin(np.deg2rad(ang)),0,np.cos(np.deg2rad(ang))])
        norm=np.linalg.norm(r,axis=1)
        dip=1e-7*(3*np.sum(r*m,axis=1)[:,None]*r/norm[:,None]**5 - m/norm[:,None]**3)
        self.assertTrue(np.all(np.linalg.norm(B-dip,axis=1)/np.linalg.norm(dip,axis=1) < .002))
        self.assertTrue(np.allclose(np.trace(G,axis1=1,axis2=2),0,atol=1e-11))

    def test_field_gradient_is_spatial_derivative(self):
        pp=np.array([[.005,0.,.065]])
        B,G=cube_field_gradient(pp,(0,0,-.01),92)
        h=1e-6
        for k in (0,2):
            p1=pp.copy();p2=pp.copy();p1[:,k]+=h;p2[:,k]-=h
            fd=(cube_field_gradient(p1,(0,0,-.01),92)[0]-cube_field_gradient(p2,(0,0,-.01),92)[0])/(2*h)
            self.assertTrue(np.allclose(fd[0],G[0,:,k],rtol=2e-6,atol=2e-9))

    def test_inertia_supports_unforced_translation(self):
        p=Parameters(drag_linear=0,drag_rot=0,dt=.001)
        q=np.r_[0.,1.,np.zeros(p.n)]
        v=np.zeros(p.n+2);v[0]=.02/p.ds
        q2,v2,*_=dynamic_step(q,v,p,0,gravity=0,contact=False,magnet=False)
        self.assertAlmostEqual(v2[0],v[0],places=7)
        self.assertAlmostEqual((q2[0]-q[0])*p.ds,.02*p.dt,places=10)

    def test_no_freely_programmed_lift_or_prescribed_path(self):
        r=self.default
        self.assertTrue(r['results']['inertia_included'])
        self.assertFalse(r['results']['field_gradient_programmed'])
        self.assertEqual(len(r['frames']),101)
        self.assertGreater(r['results']['max_B_mT'],0)
        self.assertTrue(all(f['lift_gradient_t_m'] is None for f in r['frames']))
        self.assertTrue(all('nodes_mm' in f for f in r['frames']))
        self.assertGreaterEqual(len(r['limitations']),5)

    def test_inextensible_segments_obstacle_height(self):
        r=self.default
        g=r['geometry'];ds=g['length_mm']/16
        for fr in r['frames'][::10]:
            nd=np.array(fr['nodes_mm'])
            self.assertTrue(np.allclose(np.linalg.norm(np.diff(nd,axis=0),axis=1),ds,atol=3e-6))
        self.assertGreaterEqual(g['obstacle_height_mm']/g['thickness_mm'],10)
        self.assertFalse(r['results']['crossing'])
        self.assertEqual(r['results']['airborne_frames'],0)

    def test_zero_magnetization_gives_no_driven_travel(self):
        r=calculate({'study_mode':'physical_obstacle','duration_s':2,'magnetization_ka_m':0})
        self.assertLess(abs(r['results']['travel_mm']),.02)
        self.assertFalse(r['results']['crossing'])

    def test_field_strength_weakens_with_distance(self):
        far=calculate({'study_mode':'physical_obstacle','duration_s':2,'distance_mm':120})
        self.assertLess(far['results']['max_B_mT'],self.default['results']['max_B_mT'])
        self.assertLess(far['results']['max_joint_deg'],self.default['results']['max_joint_deg'])

    def test_time_step_sensitivity_is_not_hidden(self):
        finer=solve_n52_inertial({'duration_s':2,'physical_dt_s':.0005})
        # NOT proof of full convergence. Only verify the documented default/fine comparison.
        self.assertLess(abs(finer['results']['travel_mm']-self.default['results']['travel_mm']),.25)
        self.assertLess(abs(finer['results']['peak_height_mm']-self.default['results']['peak_height_mm']),.12)

    def test_api_and_earlier_modes(self):
        self.assertEqual(read_parameters({'study_mode':'physical_obstacle'})['study_mode'],'physical_obstacle')
        self.assertEqual(calculate({'study_mode':'flat','n_steps':11})['study'],'flat')
        for invalid in ({'study_mode':'other'},{'study_mode':'physical_obstacle','magnet_x_mm':30}):
            with self.assertRaises(ValueError):read_parameters(invalid)

if __name__=='__main__':unittest.main()
