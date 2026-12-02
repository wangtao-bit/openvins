import csv
import importlib.util
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from scipy.spatial.transform import Rotation


def load(name):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).resolve().parents[1]/(name+'.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


stereo = load('compare-stereo-target')
budget = load('queue-budget')


def write(path, fields, rows):
    with path.open('w', newline='') as f:
        w = csv.writer(f); w.writerow(fields.split()); w.writerows(rows)


class StereoScore(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(); self.addCleanup(tmp.cleanup); root = Path(tmp.name)
        self.refs = [root/'left.csv', root/'right.csv']; self.runs = [root/'a', root/'b']
        stamps = 1_750_000_000_000_000_000 + np.arange(7, dtype=np.int64)*400_000_000
        self.rot = Rotation.from_euler('z', 90, degrees=True)
        for eye, path in enumerate(self.refs):
            write(path, 'ns rms x y z qx qy qz qw',
                  [(s+eye*300_000, .2, 0., i, eye*.002, *self.rot.as_quat()) for i,s in enumerate(stamps)])
        for j,run in enumerate(self.runs):
            run.mkdir(); subset = [(i,s) for i,s in enumerate(stamps) if not (j and i==6)]
            write(run/'frames.csv','event timestamp pose_stamp_ns',[('frame',s/1e9,s+6_000_000+i*125_000) for i,s in subset])
            write(run/'frames.csv.publish.csv', 'pose_stamp_ns', [(s+6_000_000+i*125_000,) for i,s in subset])
            write(run/'pose.csv','stamp_ns wall_monotonic x y z qx qy qz qw',
                  [(s+6_000_000+i*125_000, i*.4+.018, 1+i, 3., float(j and i>=3)*.007, 0,0,0,1) for i,s in subset])
            write(run/'cam-stages.csv','stamp_ns deadline',[(s+300_000, i*.4) for i,s in enumerate(stamps)])

    def test_common_exposures_and_fixed_rigid_alignment(self):
        r=stereo.compare(*self.refs, self.runs); self.assertEqual((r['common_anchor'],r['common_evaluation']), (3,3))
        self.assertAlmostEqual(r['stereo_reference_disagreement_mm']['max'],2.)
        for i,run in enumerate(self.runs):
            s=r['runs'][str(run)]; self.assertEqual(s['matched_reference_count'],7-i)
            for eye in (0,1):
                self.assertAlmostEqual(s[f'target_eye{eye}']['position_mm']['p50'],i*7.)
                self.assertAlmostEqual(s[f'target_eye{eye}']['attitude_deg']['max'],0.)
            self.assertAlmostEqual(s['latency_ms']['p95'],18.)
            self.assertAlmostEqual(s['offset_min_last_max_ms'][1],6+.125*(6-i))

    def test_missing_or_inconsistent_writes_not_accepted(self):
        f=self.runs[1]/'frames.csv.publish.csv'; f.unlink()
        with self.assertRaisesRegex(ValueError,'DDS write profile'): stereo.compare(*self.refs,self.runs)
        write(f,'pose_stamp_ns',[(17,)])
        with self.assertRaisesRegex(ValueError,'DDS pose writes'): stereo.compare(*self.refs,self.runs)

    def test_duplicate_pose_or_reference_rejected(self):
        with self.assertRaisesRegex(ValueError,'duplicate run'): stereo.compare(*self.refs,self.runs[:1]*2)
        p=self.refs[0];lines=p.read_text().splitlines();p.write_text('\n'.join(lines+[lines[-1]])+'\n')
        with self.assertRaisesRegex(ValueError,'strictly increasing'): stereo.compare(*self.refs,self.runs)

    def test_tolerance_units_and_reuse(self):
        stamps=np.array([10_000_000,20_000_000]); t=np.array([10_000_999,20_001_000]);self.assertEqual(stereo.closest(stamps,t,1000)[1].tolist(),[True,False])
        with self.assertRaisesRegex(ValueError,'ambiguous'): stereo.closest(stamps,np.array([9_999_990,10_000_001]),1000)


class QueueBudget(unittest.TestCase):
    def setUp(self):
        self.f=[dict(event='frame',timestamp=i*.03, dequeue_mono_s=i*.05,queue_size=i, queue_wait_ms=i*20.) for i in range(3)]
        self.s=[dict(timestamp=i*.03,stage=k,start_mono_s=i*.05+a,end_mono_s=i*.05+b) for i in range(3) for k,a,b in [('replenish',0,.015),('track_merge',.03,.045)]]

    def test_overlap_limited_by_available_gap(self):
        r=budget.analyze(self.f,self.s,3); self.assertAlmostEqual(r['dequeue_hz'],20.)
        self.assertAlmostEqual(r['original_schedule_model']['remaining_mean_ms'],45.)

    def test_reject_incomplete_or_already_overlapping_baseline(self):
        with self.assertRaisesRegex(ValueError,'missing paired'): budget.analyze(self.f,self.s[2:],3)
        self.s[1]['end_mono_s']=.06
        with self.assertRaisesRegex(ValueError,'serial baseline'): budget.analyze(self.f,self.s,3)
