import importlib.util
import unittest
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

spec = importlib.util.spec_from_file_location('clock', Path(__file__).resolve().parents[1]/'check-target-clock.py')
clock = importlib.util.module_from_spec(spec); spec.loader.exec_module(clock)


class ClockTest(unittest.TestCase):
    def case(self, offset_ms, constant=False, hole=False):
        origin = 1795957384963856128
        ti = np.arange(2001, dtype=np.int64)*2500000
        tc = np.arange(100, 4900, 50, dtype=np.int64)*1000000
        if hole: ti = ti[(ti <= 2000000000) | (ti >= 2500000000)]
        t = ti*1e-9; c = tc*1e-9 + offset_ms*.001
        w = np.zeros((len(t),3)); w[:,2] = 2. if constant else 2.+np.sin(8*t)
        v = np.zeros((len(c),3)); v[:,2] = 2*c if constant else 2*c-np.cos(8*c)/8
        return clock.compare(ti+origin,w,tc+origin,Rotation.from_rotvec(v).as_quat(),np.zeros(len(c)),np.arange(-12,13))

    def test_clock_sign_and_epoch(self):
        for ms in (-9, 7):
            self.assertEqual(self.case(ms)['lowest_median_tested_ms'], ms)

    def test_constant_rate_does_not_identify_time(self):
        self.assertEqual(self.case(7,constant=True)['status'], 'flat_profile')

    def test_gap_not_bridged(self):
        full = self.case(7); gapped = self.case(7,hole=True)
        self.assertEqual(gapped['lowest_median_tested_ms'], 7)
        self.assertLess(gapped['covered_intervals'], full['covered_intervals'] - 9)


if __name__ == '__main__': unittest.main()
