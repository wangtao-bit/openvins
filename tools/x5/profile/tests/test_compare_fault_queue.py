import importlib.util
import tempfile
import unittest
from pathlib import Path

spec = importlib.util.spec_from_file_location('compare_fault_queue', Path(__file__).resolve().parents[1]/'compare-fault-queue.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class SameExposures(unittest.TestCase):
    def setUp(self):
        self.ids = [1796133600000000000+i*33333333 for i in range(96)]
        self.run = [dict(event='frame', timestamp=format(s/1e9, '.9f'), dequeue_mono_s=i/30,
                         queue_size=1, queue_wait_ms=10) for i,s in enumerate(self.ids)]
        self.old = [dict(r, queue_size=2+i//3, queue_wait_ms=20+i*5, dequeue_mono_s=i/22)
                    for i,r in enumerate(self.run[:70])]

    def test_different_tails_and_drained_replay(self):
        for i in range(40, 70):
            self.run[i]['queue_size'] = 1+(i-40)//5
        out = module.compare(self.ids, self.old, [dict(self.run[0], timestamp='1')]+self.run)
        self.assertEqual(out['matched_zero_based_indices'], [40, 69])
        self.assertEqual(out['replay_final_30']['queue_first_last'], [6, 1])
        self.assertEqual(out['replay_same_exposures']['queue_first_last'], [1, 6])
        self.assertEqual(out['incident']['queue_medians_10_frames'], [16.5, 20, 23])
        self.assertGreater(out['incident']['excess_dequeue_time_ms'], 300)

    def test_refuse_unmatched_or_invalid_data(self):
        old, run = self.old, self.run
        cases = {
            'missing end': (old, run[:-1]),
            'reordered': (old, run[:7]+run[7:9][::-1]+run[9:]),
            'duplicate': (old, run[:42]+[run[41]]+run[43:]),
            'late preamble frame': (old, run+[dict(run[0], timestamp='1')]),
            'missing incident exposure': (old[:-18]+old[-17:], run),
            'invalid wait': (old, run[:55]+[dict(run[55], queue_wait_ms='nan')]+run[56:]),
            'invalid clock': (old, run[:55]+[dict(run[55], dequeue_mono_s=0)]+run[56:]),
        }
        for why, (incident, replay) in cases.items():
            with self.subTest(why=why), self.assertRaises(ValueError):
                module.compare(self.ids, incident, replay)

    def test_refuse_different_fault(self):
        with tempfile.TemporaryDirectory() as d:
            window = Path(d)
            (window/'complete.txt').write_text('no IMU during stereo startup\n')
            with self.assertRaisesRegex(ValueError, 'not a saved stereo queue overflow'):
                module.compare_run(window, window)
