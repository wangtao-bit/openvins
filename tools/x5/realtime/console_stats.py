"""Read either operator-console language; missing fields stay missing."""
import re


def shutdown_counts(log):
    rows = re.findall(r'(?:ordered: imu_rx=|【退出统计】惯性数据：收到=)[^\n]*', log)
    if not rows:
        return {}
    row = rows[-1]
    for label, key in [('收到', 'imu_rx'), ('送入估计器', 'imu_fed'), ('最大间隔', 'max_imu_gap_ms'),
                       ('接收', 'cam_accepted'), ('处理完成', 'frames_done'), ('队列峰值', 'queue_peak'),
                       ('按频率跳过', 'rate_skips'), ('时间不同步跳过', 'skew_skips'), ('累计过载跳帧', 'overload_skips_total')]:
        row = row.replace(label + '=', key + '=')
    return dict(re.findall(r'(\w+)=([\d.]+)', row))


def stopped_on_fault(log):
    return 'stopping estimator output' in log or '【定位故障】' in log
