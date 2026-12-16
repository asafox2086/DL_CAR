"""Synthetic fixtures only. Units mm and rad."""
import unittest
import sys
sys.dont_write_bytecode = True
import numpy as np
from geometry_fit import fit


class TestFit(unittest.TestCase):
    def setUp(self):
        self.x = np.array([[0.,0,0],[120,0,0],[0,80,0],[40,5,90],[20,-41,72]])

    def test_rigid_fit(self):
        a, b, c = 0.41, -0.32, 0.73
        ca, cb, cc = np.cos([a,b,c])
        sa, sb, sc = np.sin([a,b,c])
        r = np.array([[cc,-sc,0],[sc,cc,0],[0,0,1]]) @ np.array(
            [[cb,0,sb],[0,1,0],[-sb,0,cb]]) @ np.array([[1,0,0],[0,ca,-sa],[0,sa,ca]])
        t = [37.22,-75.1,93.25]
        f = fit(self.x, self.x @ r.T + t)
        np.testing.assert_allclose(f["xyz_mm"], t, atol=1e-10)
        np.testing.assert_allclose(f["rpy_rad"], [a,b,c], atol=1e-10)
        self.assertLess(f["max_mm"], 1e-10)

    def test_planar(self):
        self.assertLess(fit(self.x[:3], self.x[:3])["rms_mm"], 1e-10)

    def test_invalid_points(self):
        for pts in (self.x[:2], np.zeros((3,3)),np.arange(15).reshape(5,3),
                    self.x + np.inf, self.x + np.nan):
            with self.assertRaises(ValueError):
                fit(pts, pts)

    def test_no_scaling_or_reflection(self):
        for y in (self.x*2, self.x * np.array([-1,1,1])):
            f = fit(self.x, y)
            self.assertAlmostEqual(np.linalg.det(f["R"]), 1)
            self.assertGreater(f["rms_mm"], 1)


if __name__ == "__main__":
    unittest.main()
