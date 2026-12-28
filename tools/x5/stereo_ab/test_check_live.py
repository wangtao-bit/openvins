#!/usr/bin/env python3
"""Regression checks for the offline live-log reader. No ROS required."""
import csv
import json
from pathlib import Path
import tempfile
import unittest

from check_live import summarize


class CheckLiveTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.pairs, self.drift, self.pubs = [], [], []
        for i, speed in enumerate([None, 4, 7, 1, 9, 10, 6]):
            stamp = 1000+i if i else -1
            self.pairs.append(dict(timestamp=10+i, pose_stamp_ns=stamp, pair_callback_mono_s=20+i,
                                   queue_wait_ms=5, stereo_observed_pairs=8))
            self.drift.append(dict(cam_s=10+i, pose_stamp_ns=stamp, frame=i+1, prop_max_gyro_radps=speed or 'nan',
                                   route='零速分支' if i == 5 else '视觉分支', temporal_msckf=int(i == 6),
                                   slam_used=0, landmarks_added=0, prop_max_gap_ms='nan', triangulated_count=1,
                                   tri_bad_depth=1, triangulation_bad_condition=0))
            if i:
                self.pubs.append(dict(pose_stamp_ns=stamp, pose_end_mono_s=20+i+i/100))

    def run_summary(self, **kwargs):
        for name, rows in [('frames.csv', self.pairs), ('frames.csv.drift.csv', self.drift),
                           ('frames.csv.publish.csv', self.pubs)]:
            with (self.folder/name).open('w', encoding='utf8', newline='') as f:
                writer = csv.DictWriter(f, fieldnames=rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)
        return summarize(self.folder, **kwargs)

    def test_filter_and_zero_velocity(self):
        r = self.run_summary()
        self.assertEqual([r[k] for k in ['n','first','last','missing','longest','peak_frame','temporal']],
                         [5,2,7,3,2,6,1])
        self.assertAlmostEqual(r['latency_p95_ms'], 58)
        self.assertAlmostEqual(r['tri_pct'], 50)
        self.assertEqual(r['over_period'], 3)
        self.assertEqual(self.run_summary(start=1, stop=3)['n'], 2)
        self.assertEqual(self.run_summary(gyro=0)['n'], 6)

    def test_published_clone_warmup(self):
        self.drift[2]['route'] = '等待历史位姿'
        r = self.run_summary(gyro=0)
        self.assertEqual((r['n'], r['window_missing'], r['window_longest']['frames']), (6, 3, 2))
        self.drift[2]['route'] = '未知分支'
        with self.assertRaisesRegex(ValueError, '处理分支'):
            self.run_summary(gyro=0)

    def test_full_window_includes_slow_frames_and_respects_time_limits(self):
        self.drift[3]['prop_max_gyro_radps'] = 'nan'
        r = self.run_summary()
        self.assertEqual((r['missing'], r['longest'], r['window_missing']), (3, 2, 4))
        self.assertEqual(r['window_longest'], dict(first=2, last=5, frames=4, span_ms=3000))
        cut = self.run_summary(start=2, stop=4)
        self.assertEqual(cut['window_longest'], dict(first=3, last=4, frames=2, span_ms=1000))
        self.assertIsNone(self.run_summary(start=5)['window_longest'])

    def test_full_window_breaks_at_unpublished_or_stationary_frames(self):
        self.pairs[2]['pose_stamp_ns'] = self.drift[2]['pose_stamp_ns'] = -1
        self.pubs.pop(1)
        self.drift[6]['temporal_msckf'] = 0
        r = self.run_summary(gyro=0)
        self.assertEqual(r['window_missing'], r['missing'])
        self.assertEqual(r['window_longest'], dict(first=4, last=5, frames=2, span_ms=1000))

    def test_expected_skips_must_match_the_entire_run(self):
        self.pubs.pop(1)
        with self.assertRaisesRegex(ValueError, '缺少位姿发布记录'):
            self.run_summary()
        for count in (-1, 2):
            with self.assertRaisesRegex(ValueError, '跳过帧数'):
                self.run_summary(expected_skips=count)
        r = self.run_summary(expected_skips=1, gyro=0)
        self.assertFalse(r['protection_recorded'])
        self.assertEqual(r['skipped_stamps_ns'], [1002])
        self.assertEqual((r['n'], r['window_longest']['frames']), (5, 2))
        self.assertEqual(self.run_summary(expected_skips=1, start=4)['skipped_stamps_ns'], [1002])

    def test_suspension_and_reset_are_counted_before_pose_and_gyro_filters(self):
        for d in self.drift:
            d.update(pose_valid=1, imu_change=0, stationary_reset=0)
        self.drift[1].update(landmarks_added=3, imu_change=2)
        self.drift[2].update(pose_valid=0, imu_change=1)
        self.drift[3].update(stationary_reset=1)
        with self.assertRaisesRegex(ValueError, '停发标记'):
            self.run_summary()
        self.pairs[2]['pose_stamp_ns'] = self.drift[2]['pose_stamp_ns'] = -1
        self.pubs.pop(1)
        r = self.run_summary()
        self.assertTrue(r['protection_recorded'])
        self.assertEqual((r['suspended_frames'], r['imu_timing_changes'], r['imu_calibration_changes'], r['stationary_resets']),
                         (1, 1, 1, 1))
        self.assertEqual(r['missing'], 2)  # A new landmark alone does not constrain motion.
        cut = self.run_summary(start=3)
        self.assertEqual((cut['suspended_frames'], cut['imu_timing_changes'], cut['stationary_resets']), (0, 0, 1))
        with self.assertRaisesRegex(ValueError, '停发 1 帧'):
            self.run_summary(start=2, stop=3)

    def test_missing_measurements_are_not_zero(self):
        self.drift[1].update(prop_max_gyro_radps='nan', triangulated_count=0, tri_bad_depth=0)
        r = self.run_summary(stop=2, gyro=0)
        for k in ['peak_rad_s', 'peak_frame', 'interval_p95_ms', 'imu_max_gap_ms', 'tri_pct']:
            self.assertIsNone(r[k])
        self.assertEqual(r['window_without_gyro'], 1)
        json.dumps(r, allow_nan=False)

    def test_empty_or_invalid_filter(self):
        for kwargs in [dict(start=9), dict(gyro=11), dict(start=-1), dict(stop=0),
                       dict(start=1,stop=1), dict(gyro=float('nan')), dict(gyro=-1)]:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                self.run_summary(**kwargs)

    def test_missing_publish_outside_selection(self):
        self.pubs.pop()
        with self.assertRaisesRegex(ValueError, '缺少位姿'):
            self.run_summary(stop=3)

    def test_wrong_time(self):
        self.drift[2]['cam_s'] += 0.5
        with self.assertRaisesRegex(ValueError, '不匹配'):
            self.run_summary()

    def test_truncated_trace(self):
        self.drift.pop()
        with self.assertRaisesRegex(ValueError, '行数不同'):
            self.run_summary()

    def test_invalid_frame(self):
        self.drift[1]['frame'] += 1
        with self.assertRaisesRegex(ValueError, '帧号不连续'):
            self.run_summary()

    def test_bad_publish_clock(self):
        self.pubs[1]['pose_end_mono_s'] -= 2
        with self.assertRaisesRegex(ValueError, '不递增'):
            self.run_summary()

    def test_negative_latency(self):
        self.pairs[1]['pair_callback_mono_s'] += 1
        with self.assertRaisesRegex(ValueError, '延迟'):
            self.run_summary()

    def fill_details(self):
        for i, (f, d) in enumerate(zip(self.pairs, self.drift)):
            f.update(msckf_candidates=4, msckf_short=2, msckf_refinement_reject=0)
            d.update(end_bax_mps2=[0, 2, 2, 5, 3, 3, 3][i], end_bay_mps2=0, end_baz_mps2=0,
                     refine_low_baseline=0, ms_gate_rejected=1, msckf_used=0)

    def test_details_count_tracks_and_compare_adjacent_states(self):
        self.fill_details()
        self.drift[1].update(ms_gate_rejected=0, msckf_used=1)
        self.drift[2].update(ms_gate_rejected=0)
        r = self.run_summary(details=True)
        self.assertEqual([d['frame'] for d in r['missing_rows']], [2, 3, 5])
        self.assertEqual(r['missing_rows'][0]['same_clone'], 1)
        self.assertEqual(r['missing_rows'][1]['other_post_gate'], 1)
        self.assertEqual(r['missing_rows'][2]['gate'], 1)
        self.assertEqual(r['peak_bias_step']['frame'], 5)
        self.assertEqual(r['peak_bias_step']['mps2'], 2)
        self.assertIsNone(self.run_summary(details=True, stop=2)['peak_bias_step'])
        json.dumps(r, allow_nan=False)

    def test_imu_gap_diagnostics_respect_motion_filter(self):
        self.fill_details()
        self.drift[1]['prop_max_gap_ms'] = 3.75
        self.drift[2]['prop_max_gap_ms'] = 5
        self.drift[3]['prop_max_gap_ms'] = 7.5
        self.assertEqual(self.run_summary(details=True)['imu_gap_rows'], [{'frame': 3, 'gap_ms': 5}])
        self.assertEqual(self.run_summary(gyro=0, start=3, details=True)['imu_gap_rows'],
                         [{'frame': 4, 'gap_ms': 7.5}])
        self.assertNotIn('imu_gap_rows', self.run_summary())

    def test_invalid_imu_gap(self):
        for invalid in [-1, float('inf')]:
            self.drift[1]['prop_max_gap_ms'] = invalid
            with self.assertRaisesRegex(ValueError, '间隔无效'):
                self.run_summary()

    def test_inconsistent_rejection_counts(self):
        self.fill_details()
        self.pairs[1]['msckf_short'] = 4
        with self.assertRaisesRegex(ValueError, '数量不一致'):
            self.run_summary(details=True)

    def test_missing_bias_details(self):
        self.fill_details()
        self.drift[1]['end_bax_mps2'] = 'nan'
        with self.assertRaisesRegex(ValueError, '零偏无效'):
            self.run_summary(details=True)


if __name__ == '__main__':
    unittest.main()
