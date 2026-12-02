import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'realtime'))
from console_stats import shutdown_counts, stopped_on_fault


class ConsoleStatsTest(unittest.TestCase):
    def test_language_does_not_change_shutdown_counts(self):
        en = ('ordered: imu_rx=2912 imu_fed=2898 max_imu_gap_ms=2.527 cam_accepted=216 '
              'frames_done=216 queue_peak=6 rate_skips=1 skew_skips=2 overload_skips_total=3')
        zh = ('【退出统计】惯性数据：收到=2912 条，送入估计器=2898 条，最大间隔=2.527 毫秒；'
              '双目图像：接收=216 对，处理完成=216 对，队列峰值=6 对；按频率跳过=1 对，'
              '时间不同步跳过=2 对，累计过载跳帧=3 对')
        self.assertEqual(shutdown_counts(en), shutdown_counts(zh))
        self.assertEqual(shutdown_counts(zh)['overload_skips_total'], '3')

    def test_periodic_report_is_not_a_shutdown(self):
        self.assertEqual(shutdown_counts('【实时处理】累计处理=120 对，累计过载跳帧=0 对'), {})

    def test_fault_in_either_language(self):
        for msg in ['ordered: stereo queue full; stopping estimator output', '【定位故障】双目图像队列已满']:
            self.assertTrue(stopped_on_fault(msg))
        self.assertFalse(stopped_on_fault('【零速更新】接受静止判断'))
