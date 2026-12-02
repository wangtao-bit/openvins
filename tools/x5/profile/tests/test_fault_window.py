"""A plausible-looking pose stream alone must never certify a fault replay."""
import csv
import importlib.util
from pathlib import Path
import tempfile
import unittest

import numpy as np


path = Path(__file__).resolve().parents[1] / 'check-fault-window.py'
spec = importlib.util.spec_from_file_location('fault_window', path)
fault = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fault)


def write(path, table):
    with path.open('w', newline='') as out:
        csv.writer(out).writerows(table)


class FaultReplay(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(); self.addCleanup(tmp.cleanup)
        root = Path(tmp.name); self.window = root / 'window'; self.run = root / 'run'
        self.run.mkdir(); self.window.mkdir()
        self.cam = 4_000_000_000 + np.arange(32) * 33_333_333
        self.imu = np.arange(self.cam[0]-5_000_000, self.cam[-1]+5_000_000, 2_500_000)
        self.sent = list(self.imu[1:]); self.poses = [[s, 50+(s-self.cam[0])*1e-9+.025] for s in self.cam]
        write(self.window/'pairs.csv', [['left_ns', 'right_ns']] + [[s,s-100] for s in self.cam]); write(self.window/'imu0.csv', [['stamp_ns']]+[[s] for s in self.imu]); (self.run/'epoch').write_text('50')
        write(self.run/'cam-send.csv', [[s,.002] for s in self.cam]); write(self.run/'imu-send.csv', [[s,.00015] for s in self.sent])
        write(self.run/'frames.csv', [['timestamp','pose_stamp_ns','event','queue_size','dequeue_mono_s','queue_wait_ms']]+[[s*1e-9,s,'frame',1,50+(s-self.cam[0])*1e-9+.01,3] for s in self.cam]); write(self.run/'frames.csv.publish.csv', [['pose_stamp_ns']]+[[s] for s in self.cam]); self.write_poses(); self.set_received(len(self.sent))

    def set_received(self, n):
        (self.run/'node.log').write_text(f'ordered: imu_rx={n} imu_fed={n-3} rate_skips=0 skew_skips=0 overload_skips_total=0\n')

    def write_poses(self):
        write(self.run/'pose.csv', [['stamp_ns','wall_monotonic']]+self.poses)

    def result(self):
        return fault.audit(self.window,self.run,None)

    def test_clean_tail_can_have_unfed_imu(self):
        r = self.result(); self.assertTrue(fault.passes(r,100)); self.assertEqual(30,r['tail_schedule']['frames'])

    def test_sender_omits_original_imu(self):
        del self.sent[30]; write(self.run/'imu-send.csv', [[s,.00015] for s in self.sent]); self.set_received(len(self.sent))
        r=self.result(); self.assertTrue(r['imu']['all_received']); self.assertFalse(r['imu']['real_stamps_complete']); self.assertFalse(fault.passes(r,100))

    def test_subscriber_loses_imu(self):
        self.set_received(len(self.sent)-1); self.assertFalse(fault.passes(self.result(),100))

    def test_source_missed_deadlines(self):
        for file, stamps, late in [('imu-send.csv',self.sent,.008),('cam-send.csv',self.cam,.085)]:
            with self.subTest(file=file):
                write(self.run/file, [[s,late] for s in stamps]); self.assertFalse(fault.passes(self.result(),100)); write(self.run/file, [[s,.00015] for s in stamps])

    def test_late_final_pose_hidden_by_p95(self):
        self.poses[-1][1] += .15; self.write_poses(); r=self.result(); self.assertLess(r['pose_latency_p95_ms'],100); self.assertFalse(fault.passes(r,100))

    def test_missing_actual_writes_on_current_binary(self):
        (self.run/'frames.csv.publish.csv').unlink(); self.assertFalse(fault.passes(self.result(),100))


if __name__ == '__main__':
    unittest.main()
