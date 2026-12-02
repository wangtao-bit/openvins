"""Compile the actual trace writer; verify skipped stages differ from zero correction."""
import csv
import io
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[4]


class DriftTraceTest(unittest.TestCase):
    def test_writer_and_scope(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / 'trace'
            program = r'''
#include "ros/DriftConsole.h"
#include <cassert>
#include <iostream>
using namespace ov_msckf;
int main() {
  DriftTrace t; ov_core::FramePerformance p;
  { DriftTrace::Scope guard(&t); assert(DriftTrace::current()==&t);
    assert(ov_core::StereoTrackTrace::current()==&t.stereo);
    { DriftTrace::Scope pause(nullptr); assert(!ov_core::StereoTrackTrace::current()); }
    assert(ov_core::StereoTrackTrace::current()==&t.stereo);
  }
  assert(!ov_core::StereoTrackTrace::current());
  assert(DriftTrace::current()==nullptr);
  DriftTrace::header(std::cout); t.write(std::cout,1,0.0,-1);
  t.zero="拒绝：速度超限"; t.route="视觉分支";
  auto &a=t.snap[DriftTrace::Start]; a.stamp=0; a.p={0,0,0}; a.v={1,0,0};
  auto &b=t.snap[DriftTrace::Prop]; b=a; b.stamp=0.03125; b.p={0.03125,0,0};
  t.snap[DriftTrace::End]=t.snap[DriftTrace::Msckf]=b;
  t.ms_gate.observe(4,1,2); t.ms_gate.observe(6,3,4); t.ms_gate.observe(8,1,4);
  struct Key { struct { float x,y; } pt; };
  std::vector<Key> points={{{0,0}},{{1,2}},{{99,99}},{{100,99}},{{-1,0}}};
  t.stereo.left.coverage(points,100,100);
  t.stereo.left.lk=12; t.stereo.right.ransac=0;
  t.reprojection(8.,4); t.reprojection(8.01,4); t.reprojection(0.,0);
  t.update_dim=7; t.ms_used=2; t.angle_sum=3; t.angle_count=2;
  t.write(std::cout,2,b.stamp,31250000);
  std::cerr << drift_summary(t,p,2);
}'''
            subprocess.run(['c++', '-std=c++14', '-I'+str(ROOT/'ov_msckf/src'),
                            '-I'+str(ROOT/'ov_core/src'), '-x', 'c++', '-', '-o', str(exe)],
                           input=program, text=True, check=True)
            run = subprocess.run([exe], capture_output=True, text=True, check=True)
        init, track = csv.DictReader(io.StringIO(run.stdout))
        self.assertNotIn(None, track)
        self.assertNotIn(None, track.values())
        self.assertEqual(init['end_px_m'], 'nan')
        self.assertEqual(track['slam_state_s'], 'nan')
        self.assertEqual(track['msckf_px_m'], track['prop_px_m'])
        self.assertEqual(track['ms_pass_peak_id'], '6')
        self.assertEqual(track['ms_pass_peak_chi2_ratio'], '0.75')
        self.assertEqual(init['mean_max_anchor_angle_deg'], 'nan')
        self.assertEqual(track['mean_max_anchor_angle_deg'], '1.5')
        self.assertEqual(track['occupied_cells_left'], '2')
        self.assertEqual(track['tracked_count_left'], '12')
        self.assertEqual(track['geometric_inliers_left'], '-1')
        self.assertEqual(track['geometric_inliers_right'], '0')
        self.assertEqual((track['reprojection_passed'],track['reprojection_tested']), ('1','2'))
        self.assertEqual((track['msckf_update_count'],track['update_dimension']), ('2','7'))
        self.assertIn('几何内点(左/右)=未执行/0', run.stderr)
        self.assertIn('滤波观测维度=7', run.stderr)
        self.assertIn('惯性预测=31.25毫米', run.stderr)
        self.assertIn('短轨迹更新=0.00毫米', run.stderr)
        self.assertIn('拒绝：速度超限', run.stderr)
