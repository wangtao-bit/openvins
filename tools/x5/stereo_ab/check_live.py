#!/usr/bin/env python3
"""Check a finished X5 run-live capture offline, without ROS or images."""
import argparse
import csv
import itertools
import json
import math
from pathlib import Path
import statistics


def read_csv(path):
    with path.open(encoding='utf-8', newline='') as stream:
        for row in csv.DictReader(stream):
            if None in row or None in row.values():
                raise ValueError(f'{path.name} 含不完整的行，请停止定位后重新复制')
            yield row


def percentile(samples, q):
    if not samples:
        return None
    values = sorted(samples)
    x = q * (len(values) - 1)
    i = int(x)
    return values[i] + (values[math.ceil(x)] - values[i]) * (x - i)


def missing_row(f, d):
    """Count distinct stages. A surviving same-clone stereo pair is not a temporal track."""
    total, short, refine = (int(f[k]) for k in ('msckf_candidates', 'msckf_short', 'msckf_refinement_reject'))
    bad, depth, ok, baseline, gate, used = (int(d[k]) for k in (
        'triangulation_bad_condition', 'tri_bad_depth', 'triangulated_count', 'refine_low_baseline',
        'ms_gate_rejected', 'msckf_used'))
    # A single-track veto happens after the innovation gate. Do not count it as a gate failure.
    other = ok - refine - gate - used
    if (min(total, short, bad, depth, ok, baseline, refine-baseline, gate, used, other) < 0 or
            total != short + bad + depth + ok):
        raise ValueError(f"第 {d['frame']} 帧 MSCKF 分阶段数量不一致")
    return dict(frame=int(d['frame']), candidates=total, short=short, condition=bad, depth=depth,
                triangulated=ok, baseline=baseline, other_refine=refine-baseline, gate=gate,
                other_post_gate=other, same_clone=used)


def summarize(folder, start=0.0, stop=math.inf, gyro=4.0, details=False, expected_skips=0):
    """Seconds are relative to the first received pair. End is exclusive."""
    if not (math.isfinite(start) and 0 <= start < stop and math.isfinite(gyro) and gyro >= 0):
        raise ValueError('需要 0 ≤ 起点 < 终点，角速度门限必须为非负有限数')
    if expected_skips < 0:
        raise ValueError('退出统计的跳过帧数必须非负')
    skipped_stamps = []
    pubs = {}
    last, last_stamp = -math.inf, -1
    for pub in read_csv(folder/'frames.csv.publish.csv'):
        stamp = int(pub['pose_stamp_ns'])
        mono = float(pub['pose_end_mono_s'])
        if stamp <= last_stamp or not math.isfinite(mono) or mono <= last:
            raise ValueError('位姿时间或发布时钟不递增')
        last_stamp = stamp
        pubs[stamp] = last = mono
    base, prev_pub, prev_cam = None, None, -math.inf
    selected, gaps, intervals, latencies, queues, counts = [], [], [], [], [], []
    longest = run = accepted = attempts = temporal = zero_support = no_gyro = 0
    peak = peak_frame = last_frame = None
    missing_rows, imu_gap_rows = [], []
    prev_bias = peak_step = None
    window_run = window_missing = 0
    protection = dict(suspended_frames=0, imu_timing_changes=0, imu_calibration_changes=0, stationary_resets=0)
    window_longest = None
    last_stamp = -1
    pairs = read_csv(folder/'frames.csv')
    traces = read_csv(folder/'frames.csv.drift.csv')
    for f, d in itertools.zip_longest(pairs, traces):
        if not f or not d:
            raise ValueError('双目与漂移记录行数不同，请检查日志是否完整')
        frame = int(d['frame'])
        if last_frame is not None and frame != last_frame + 1:
            raise ValueError('漂移日志帧号不连续')
        last_frame = frame
        cam, stamp = float(f['timestamp']), int(f['pose_stamp_ns'])
        if not math.isfinite(cam) or cam <= prev_cam or cam != float(d['cam_s']) or stamp != int(d['pose_stamp_ns']):
            raise ValueError('双目与漂移记录时间不匹配或不递增')
        prev_cam = cam
        if base is None:
            base = cam
        inside = start <= cam - base < stop
        valid, event, reset = (int(d.get(k, default)) for k, default in
                               [('pose_valid', 1), ('imu_change', 0), ('stationary_reset', 0)])
        if valid not in (0, 1) or event not in (0, 1, 2) or reset not in (0, 1):
            raise ValueError(f'第 {frame} 帧保护状态无效')
        if not valid and (stamp >= 0 or reset):
            raise ValueError(f'第 {frame} 帧停发标记与位姿记录或恢复事件冲突')
        if inside:
            protection['suspended_frames'] += 1 - valid
            protection['imu_timing_changes'] += event == 1
            protection['imu_calibration_changes'] += event == 2
            protection['stationary_resets'] += reset
        if stamp < 0:
            run, prev_pub = 0, None
            prev_bias = None
            window_run = 0
            continue
        if stamp <= last_stamp:
            raise ValueError('发布记录与估计器顺序不一致')
        last_stamp = stamp
        end = pubs.pop(stamp, None)
        if end is None:
            # The ordered publisher replaces a pending pose when its consumer lags.
            # Only accept the exact whole-run count independently recorded at exit.
            if len(skipped_stamps) >= expected_skips:
                raise ValueError(f'缺少位姿发布记录 {stamp}')
            skipped_stamps.append(stamp)
            run = window_run = 0
            prev_bias = prev_pub = None
            continue
        speed = float(d['prop_max_gyro_radps'])
        if speed < 0:
            raise ValueError('传播角速度模长不能为负数')
        if d['route'] not in ('视觉分支', '零速分支', '等待历史位姿'):
            raise ValueError('已发布帧的处理分支无法识别')
        # During clone warmup, poses may be published before visual updates begin.
        # A ZUPT is a separate constraint. Check the complete time window before
        # filtering by gyro so an occlusion before a turn cannot go unnoticed.
        used = int(d['temporal_msckf'])
        missing = d['route'] == '视觉分支' and used+int(d['slam_used']) == 0
        if inside and not math.isfinite(speed):
            no_gyro += 1
        if inside and missing:
            if window_run == 0:
                window_first_cam = cam
            window_run += 1
            window_missing += 1
            if window_longest is None or window_run > window_longest['frames']:
                window_longest = dict(first=frame-window_run+1, last=frame, frames=window_run,
                                      span_ms=1000*(cam-window_first_cam))
        else:
            window_run = 0
        if details:
            # Keep the immediate predecessor even if it fell outside the selected motion range.
            bias = tuple(float(d['end_ba'+axis+'_mps2']) for axis in 'xyz')
            if not all(map(math.isfinite, bias)):
                raise ValueError(f'第 {frame} 帧加计零偏无效')
            step = math.dist(bias, prev_bias) if prev_bias is not None else None
            prev_bias = bias
        if not inside or (gyro and (not math.isfinite(speed) or speed < gyro)):
            run, prev_pub = 0, None
            continue
        if details and step is not None and (peak_step is None or step > peak_step['mps2']):
            peak_step = dict(frame=frame, mps2=step, msckf=int(d['msckf_used']),
                             slam=int(d['slam_used']), added=int(d['landmarks_added']))
        if math.isfinite(speed) and (peak is None or speed > peak):
            peak, peak_frame = speed, frame
        latency = (end - float(f['pair_callback_mono_s'])) * 1000
        queue = float(f['queue_wait_ms'])
        if not all(math.isfinite(x) and x >= 0 for x in (latency, queue)):
            raise ValueError('无法计算回调至发布延迟或排队时间')
        if prev_pub is not None:
            intervals.append(1000*(end-prev_pub))
        prev_pub = end
        latencies.append(latency)
        queues.append(queue)
        counts.append(int(f['stereo_observed_pairs']))
        selected.append(frame)
        gap = float(d['prop_max_gap_ms'])
        if gap < 0 or math.isinf(gap):
            raise ValueError(f'第 {frame} 帧 IMU 间隔无效')
        if math.isfinite(gap):
            gaps.append(gap)
            # 1.5 sample periods at the X5 profile's 400 Hz. Propagation can split a raw interval.
            if details and gap > 3.75:
                imu_gap_rows.append(dict(frame=frame, gap_ms=gap))
        temporal += used
        if missing:
            if details:
                missing_rows.append(missing_row(f, d))
            run += 1
            zero_support += 1
            longest = max(longest, run)
        else:
            run = 0
        ok = int(d['triangulated_count'])
        accepted += ok
        attempts += ok + int(d['tri_bad_depth']) + int(d['triangulation_bad_condition'])
    if pubs:
        raise ValueError('存在未配对的位姿记录，请确认三个日志属于同一次定位')
    if len(skipped_stamps) != expected_skips:
        raise ValueError('缺失的发布记录数与退出统计的跳过帧数不符')
    if not selected and protection['suspended_frames']:
        raise ValueError(f"时间窗内停发 {protection['suspended_frames']} 帧，没有符合条件的已发布帧")
    if not selected:
        raise ValueError('没有符合条件的已发布帧，请检查时间窗或用 --gyro 0 查看全部位姿')
    extra = dict(missing_rows=missing_rows, imu_gap_rows=imu_gap_rows, peak_bias_step=peak_step) if details else {}
    return dict(n=len(selected), first=selected[0], last=selected[-1], peak_rad_s=peak, peak_frame=peak_frame,
                missing=zero_support, longest=longest, avg_pairs=statistics.mean(counts),
                temporal=temporal, triangulated=accepted, attempts=attempts,
                tri_pct=100*accepted/attempts if attempts else None,
                latency_p50_ms=percentile(latencies, .5), latency_p95_ms=percentile(latencies, .95),
                latency_max_ms=max(latencies), over_period=sum(v > 1000/30 for v in latencies),
                queue_p95_ms=percentile(queues, .95), interval_p95_ms=percentile(intervals, .95),
                imu_max_gap_ms=max(gaps, default=None), window_without_gyro=no_gyro,
                window_missing=window_missing, window_longest=window_longest, skipped_stamps_ns=skipped_stamps,
                protection_recorded='pose_valid' in d, **protection, **extra)


def main():
    parser = argparse.ArgumentParser(description='离线检查 X5 定位日志，不启动节点，不读写飞控。')
    parser.add_argument('folder', type=Path, help='同一轮定位的 xingji-run-* 文件夹')
    parser.add_argument('--start', type=float, default=0, help='起点秒数，含，首对双目为零')
    parser.add_argument('--stop', type=float, default=math.inf, help='终点秒数，不含')
    parser.add_argument('--gyro', type=float, default=4., help='传播角速度下限，默认 4 rad/s，0 取消筛选')
    parser.add_argument('--expected-skips', type=int, default=0, help='整次运行退出统计中跳过的过期实时帧数，默认 0')
    parser.add_argument('--json', action='store_true', help='输出可机器读取的结果')
    parser.add_argument('--details', action='store_true', help='列出缺少支持的帧、超过 3.75 ms 的传播间隔和加计零偏最大变化')
    args = parser.parse_args()
    try:
        result = summarize(args.folder, args.start, args.stop, args.gyro, args.details, args.expected_skips)
    except (OSError, ValueError, KeyError, csv.Error) as err:
        parser.error(str(err))
    if args.json:
        print(json.dumps(result, ensure_ascii=False, allow_nan=False))
        return
    r = {k: ('无数据' if v is None else f'{v:.2f}' if isinstance(v,float) else v) for k,v in result.items()}
    print('选中 {n} 帧，日志帧号 {first} 至 {last}，峰值 {peak_rad_s} rad/s，峰值帧号 {peak_frame}'.format(**r))
    print('缺少跨帧视觉支持 {missing} 帧，最长连续 {longest} 帧，跨帧 MSCKF 内点 {temporal}'.format(**r))
    if result['skipped_stamps_ns']:
        print('整次运行跳过的位姿时间戳（ns）', *result['skipped_stamps_ns'])
    if result['protection_recorded']:
        print('全时间窗内 IMU 周期变化 {imu_timing_changes} 次，标定计数变化 {imu_calibration_changes} 次，'
              '停发 {suspended_frames} 帧，静止恢复 {stationary_resets} 次'.format(**r))
    else:
        print('旧版日志缺少 IMU 变化和定位保护字段。')
    if result['window_longest']:
        print('同一时间窗内不限角速度，缺少跨帧支持共 {missing} 帧，最长连续 {frames} 帧，'
              '日志帧号 {first} 至 {last}，首尾图像相隔 {span_ms:.1f} ms'.format(
                  missing=result['window_missing'], **result['window_longest']))
    print('平均双目 {avg_pairs} 对，三角化成功 {triangulated}/{attempts}，成功率（%）{tri_pct}'.format(**r))
    print('回调到发布 P50 / P95 / 最大值（ms）{latency_p50_ms} / {latency_p95_ms} / {latency_max_ms}'.format(**r))
    print('超过 33.33 ms 共 {over_period} 帧，排队 P95（ms）{queue_p95_ms}，连续发布间隔 P95（ms）{interval_p95_ms}'.format(**r))
    print('传播所用 IMU 最大间隔（ms）{imu_max_gap_ms}，时间窗内缺少角速度的已发布帧 {window_without_gyro}'.format(**r))
    if args.details:
        if result['imu_gap_rows']:
            print('传播所用 IMU 间隔超过 3.75 ms 的选中帧（按 400 Hz 检查）')
            for row in result['imu_gap_rows']:
                print('第 {frame} 帧，最大间隔 {gap_ms:.3f} ms'.format(**row))
        step = result['peak_bias_step']
        if step:
            print('相邻发布帧加计零偏估计最大变化 {mps2:.4f} m/s²，第 {frame} 帧，MSCKF {msckf}，旧地标 {slam}，新增 {added}'.format(**step))
        if result['missing_rows']:
            print('缺少跨帧支持的帧，单位为轨迹数。三角化成功后继续检查基线和滤波残差。')
            print('帧号  候选  过短  病态  深度  三角化成功  基线不足  其他优化拒绝  门限拒绝  门限后未用  同时刻内点')
            for row in result['missing_rows']:
                print('{frame:4} {candidates:5} {short:5} {condition:5} {depth:5} {triangulated:11} {baseline:9} '
                      '{other_refine:13} {gate:9} {other_post_gate:11} {same_clone:11}'.format(**row))
    print('零速分支单独处理。上述数据无法给出实际位置误差或确认 IMU 丢样原因。')


if __name__ == '__main__':
    main()
