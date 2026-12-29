"""Run with python3 -Bs test_stereo_refine.py (NumPy, OpenCV, PyYAML, SciPy)."""
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial.transform import Rotation

from stereo_refine import Stereo, refine, save


class TestRefinement(unittest.TestCase):
    def setUp(self):
        self.pose = np.zeros((9, 3))
        self.pose[:, 0] = np.arange(9) * 0.04
        self.q = Rotation.from_euler("z", np.full(9, 90.), degrees=True)
        self.gap = np.zeros(9, dtype=bool)
        self.rows = [{"pose_valid": "1", "cam_s": k / 30, "pose_stamp_ns": 1234567890000000000 + k} for k in range(9)]
        self.track = (np.arange(100, 109), np.arange(9) / 30., self.pose, self.q, self.gap, self.rows)
        # A real nonzero displacement in the first IMU frame, along world X.
        self.edges = np.array([[101, 105, 80, 0.001, 0.1, 0., 0., -0.06, 0.]])

    def test_local_coordinates_and_unconstrained_steps(self):
        result = refine(self.track, self.edges)
        self.assertAlmostEqual(result[5, 0] - result[1, 0], 0.06, delta=.007)
        np.testing.assert_allclose(result[:2], self.pose[:2], atol=1e-9)
        np.testing.assert_allclose(np.diff(result[5:], axis=0), np.diff(self.pose[5:], axis=0), atol=1e-9)
        np.testing.assert_allclose(result[:, 1:], 0., atol=1e-9)

    def test_no_data_or_invalid_interval(self):
        np.testing.assert_array_equal(refine(self.track, []), self.pose)
        self.gap[3] = True
        np.testing.assert_array_equal(refine(self.track, self.edges), self.pose)
        self.gap[3] = False
        self.track[1][3:] += .1
        np.testing.assert_array_equal(refine(self.track, self.edges), self.pose)
        self.edges[0, 1] = 109
        with self.assertRaises(ValueError):
            refine(self.track, self.edges)

    def test_invalid_output_and_reset(self):
        self.rows[6]['pose_valid'] = '0'
        self.gap[6] = True
        result = refine(self.track, self.edges)
        np.testing.assert_allclose(result[6:], self.pose[6:], atol=1e-9)
        with TemporaryDirectory() as out:
            save(Path(out), self.track, result)
            lines = (Path(out) / 'trajectory.tum').read_text().splitlines()
            self.assertEqual(len(lines), 8)
            self.assertTrue(lines[-1].startswith('1234567890.000000008 '))

    def test_reject_unrectified(self):
        config = Path(__file__).resolve().parents[3] / 'config/x5_fc_rt/kalibr_imucam_chain.yaml'
        with self.assertRaisesRegex(ValueError, "rectified"):
            Stereo(config, config.parent)


if __name__ == "__main__":
    unittest.main()
