"""Regression checks for signed N52 geometry added for ME696 lab setup.

Run from repository root:
    python -m unittest tests.test_experiment_geometry -v

These are geometry/API checks, not validation of the real soft robot.
"""
import unittest
import numpy as np

from simulator.models.n52_inertial import (
    Parameters, geometry, magnet_load, contact_load, solve_n52_inertial,
)
from web3d.server import read_parameters


class GeometryTests(unittest.TestCase):
    def test_legacy_magnet_below_tracks_distance(self):
        p = read_parameters({"study_mode": "physical_obstacle", "distance_mm": 100})
        self.assertEqual(p["magnet_z_mm"], -100)

    def test_lab_offsets_and_pole(self):
        p = read_parameters({
            "study_mode": "physical_flat", "magnet_x_mm": -60,
            "magnet_z_mm": 85, "magnet_initial_deg": 180, "turn_deg": 0,
        })
        self.assertEqual(p["magnet_x_mm"], -60)
        self.assertEqual(p["magnet_z_mm"], 85)
        self.assertEqual(p["magnet_initial_deg"], 180)

    def test_reversing_pole_reverses_field_at_fixed_geometry(self):
        base = Parameters(n=16, magnet_x_m=-0.060, magnet_z_m=0.085,
                          magnet_distance_m=0.060, total_turn_deg=0)
        q = np.r_[0., base.thickness_m/(2*base.ds), np.zeros(base.n)]
        _, mids, _, jmid, _ = geometry(q, base)
        _, field_n, _, _, _, _ = magnet_load(q, base, 0., mids, jmid)
        south = Parameters(**{**base.__dict__, "magnet_initial_deg": 180})
        _, field_s, _, _, _, _ = magnet_load(q, south, 0., mids, jmid)
        np.testing.assert_allclose(field_n, -field_s, atol=1.e-9)

    def test_lab_flat_has_no_obstacle(self):
        p = Parameters(n=16, obstacle_enabled=False)
        q = np.r_[.0035/p.ds, .001/p.ds, np.zeros(p.n)]
        nodes, _, jnode, _, _ = geometry(q, p)
        _, _, _, counts, _ = contact_load(nodes, jnode, np.zeros(p.n+2), p)
        self.assertEqual(counts["wall"], 0)
        self.assertEqual(counts["top"], 0)


if __name__ == "__main__":
    unittest.main()
