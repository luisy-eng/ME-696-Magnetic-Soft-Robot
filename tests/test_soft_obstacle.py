"""ME696 Step 4C tests. Run from project root: python -m pytest -q tests/test_soft_obstacle.py"""
import unittest
import numpy as np
from web3d.server import calculate, read_parameters


class FlexibleObstacleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.default=calculate({'study_mode':'soft_obstacle','duration_s':2.0})

    def test_changes_shape_and_remains_inextensible(self):
        f=self.default['frames'];g=self.default['geometry']
        ext=np.array([v['end_to_end_mm'] for v in f])
        self.assertGreater(float(ext.max()-ext.min()),0.3)
        desired=g['length_mm']/16
        for v in f[::10]:
            nodes=np.asarray(v['nodes_mm'])
            d=np.linalg.norm(np.diff(nodes,axis=0),axis=1)
            self.assertTrue(np.allclose(d,desired,atol=3e-6))
        self.assertEqual(len(f),121)

    def test_obstacle_is_10t_and_result_is_conditional(self):
        r=self.default['results'];g=self.default['geometry']
        self.assertGreaterEqual(g['obstacle_height_mm'],10*g['thickness_mm']-1e-8)
        self.assertTrue(r['crossing'])
        self.assertIsNotNone(r['clearance_time_s'])
        self.assertGreater(r['peak_height_mm'],g['obstacle_height_mm'])
        self.assertLess(r['max_contact_penetration_mm'],.015)
        self.assertTrue(any(f['contact']!='free' for f in self.default['frames']))
        self.assertIn('SIMULATION ONLY',self.default['mode'])
        self.assertGreater(len(self.default['limitations']),3)

    def test_no_lift_blocks_10t_obstacle(self):
        trial=calculate({'study_mode':'soft_obstacle','duration_s':2,
                         'lift_gradient_t_m':0,'drive_gradient_t_m':1.4})
        self.assertFalse(trial['results']['crossing'])
        self.assertGreater(trial['results']['wall_contacts'],0)

    def test_no_magnetic_input_cannot_move_robot(self):
        trial=calculate({'study_mode':'soft_obstacle','duration_s':2,
                         'lift_gradient_t_m':0,'drive_gradient_t_m':0,
                         'bend_field_mt':0})
        self.assertFalse(trial['results']['crossing'])
        self.assertAlmostEqual(trial['results']['travel_mm'],0,places=5)
        self.assertEqual(trial['results']['max_B_mT'],0)

    def test_distinct_bend_field_changes_trajectory(self):
        trial=calculate({'study_mode':'soft_obstacle','duration_s':2,
                         'bend_field_mt':0})
        d=abs(self.default['results']['travel_mm']-trial['results']['travel_mm'])
        self.assertGreater(d,.05)
        self.assertTrue(any(f['bend_field_mt']>0 for f in self.default['frames']))
        self.assertTrue(all(f['bend_field_mt']==0 for f in trial['frames']))

    def test_invalid_parameter_rejected(self):
        for obj in [{'study_mode':'soft_obstacle','bend_field_mt':100},
                    {'study_mode':'soft_obstacle','obstacle_ratio':8}]:
            with self.assertRaises(ValueError):read_parameters(obj)

    def test_step4b_still_available(self):
        out=calculate({'study_mode':'obstacle','duration_s':2})
        self.assertEqual(out['study'],'obstacle')
        self.assertNotIn('shape_extension_change_mm',out['results'])


if __name__=='__main__':unittest.main()
