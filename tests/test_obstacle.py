"""Regression tests for Step 4B contact/gradient model; run pytest -q tests/test_obstacle.py."""
import math
import unittest
import numpy as np

from simulator.models.deformation import SheetParameters
from simulator.models.obstacle_exploration import (
    gradient_tensor, sample_centerline, solve_obstacle_study,
)
from web3d.server import read_parameters, calculate


class ObstacleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.study = calculate({'study_mode':'obstacle','duration_s':2.})

    def test_valid_field_gradient_maxwell_constraints(self):
        m = np.array([1e-5,2e-5])
        G=gradient_tensor(m,1.4,4.5)
        self.assertAlmostEqual(np.trace(G),0.,places=12)
        self.assertTrue(np.allclose(G,G.T))
        self.assertTrue(np.allclose(G @ m,np.linalg.norm(m)*np.array([1.4,4.5])))

    def test_complete_step_traversal_exceeds_ten_thicknesses(self):
        out=self.study
        g=out['geometry'];r=out['results']
        self.assertGreaterEqual(g['obstacle_height_mm'],10*g['thickness_mm'])
        self.assertTrue(r['crossing'])
        self.assertIsNotNone(r['clearance_time_s'])
        self.assertLess(r['clearance_time_s'],2)
        self.assertGreater(r['peak_height_mm'],g['obstacle_height_mm'])
        self.assertTrue(r['landed'])
        self.assertGreater(len(out['frames']),100)

    def test_no_floor_or_obstacle_penetration_in_frames(self):
        g=self.study['geometry'];radius=g['thickness_mm']*.5
        x0,x1=g['obstacle_x0_mm'],g['obstacle_x1_mm'];h=g['obstacle_height_mm']
        for frame in self.study['frames']:
            beads=sample_centerline(np.asarray(frame['nodes_mm']),divisions=8)
            self.assertGreaterEqual(float(beads[:,1].min()),radius-2e-5)
            overlap=((beads[:,0]>x0-radius+2e-5) &
                     (beads[:,0]<x1+radius-2e-5) &
                     (beads[:,1]<h+radius-2e-5))
            self.assertFalse(bool(overlap.any()),msg=f'contact violation t={frame["t_s"]}')

    def test_zero_gradient_does_not_traverse(self):
        out=calculate({'study_mode':'obstacle','duration_s':2.,
                       'lift_gradient_t_m':0.,'drive_gradient_t_m':0.})
        self.assertFalse(out['results']['crossing'])
        self.assertAlmostEqual(out['results']['travel_mm'],0,places=6)

    def test_horizontal_only_hits_wall(self):
        out=calculate({'study_mode':'obstacle','duration_s':2.,
                       'lift_gradient_t_m':0.,'drive_gradient_t_m':1.4})
        self.assertFalse(out['results']['crossing'])
        self.assertGreater(out['results']['wall_contacts'],0)

    def test_no_magnetization_no_magnetic_travel(self):
        out=calculate({'study_mode':'obstacle','duration_s':2.,
                       'magnetization_ka_m':0.})
        self.assertFalse(out['results']['crossing'])
        self.assertAlmostEqual(out['results']['travel_mm'],0.,places=6)

    def test_invalid_study_inputs_rejected(self):
        with self.assertRaises(ValueError):read_parameters({'study_mode':'unknown'})
        with self.assertRaises(ValueError):read_parameters({'study_mode':'obstacle',
                                                              'lift_gradient_t_m':100})

    def test_timestep_sensitivity(self):
        half=calculate({'study_mode':'obstacle','duration_s':2.,
                        'integration_dt_s':.0005})
        ref=self.study
        self.assertEqual(half['results']['crossing'],ref['results']['crossing'])
        self.assertLess(abs(half['results']['travel_mm']-
                            ref['results']['travel_mm']),0.05)

    def test_flat_step_2f_remains_default(self):
        out=calculate({'n_steps':11})
        self.assertEqual(out['study'],'flat')
        self.assertEqual(len(out['frames']),11)
        self.assertNotIn('crossing',out['results'])


if __name__=='__main__':unittest.main()
