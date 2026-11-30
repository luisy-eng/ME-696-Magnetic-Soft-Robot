import unittest
from web3d.server import calculate, read_parameters

class BrowserModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.out = calculate({'n_steps': 11})

    def test_returns_true_numerical_pose_frames(self):
        s=self.out
        self.assertEqual(len(s['frames']),11)
        self.assertEqual(len(s['frames'][0]['nodes_mm']),17)
        self.assertEqual(len(s['frames'][0]['field']),5)
        self.assertEqual(len(s['frames'][0]['profile']),16)

    def test_floor_clearance(self):
        s=self.out
        minz=min(n[1] for f in s['frames'] for n in f['nodes_mm'])
        self.assertAlmostEqual(minz, .185/2, delta=.000003)

    def test_obstacle_ratio_is_at_least_ten(self):
        s=self.out
        self.assertGreaterEqual(s['geometry']['obstacle_height_mm'],10*s['geometry']['thickness_mm'])

    def test_magnetic_field_arrows_are_nonzero(self):
        self.assertGreater(self.out['results']['max_B_mT'],0)

    def test_rejects_nonphysical_distance(self):
        with self.assertRaises(ValueError):read_parameters({'distance_mm':0})

    def test_rejects_nan(self):
        with self.assertRaises(ValueError):read_parameters({'phase_deg':float('nan')})

if __name__=='__main__':unittest.main()
