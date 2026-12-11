#!/usr/bin/env python3
"""Subscribe to ROS 2 Odometry and measure manually marked return-to-fixture windows."""
import argparse
import csv
import json
import os
from pathlib import Path
import select
import sys
import time
from datetime import datetime, timezone

from repeatability_core import Sample, Session, summarize

RAW_FIELDS = ['stamp_ns', 'receive_monotonic_ns', 'frame_id', 'child_frame_id',
              'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw', 'window_id']
TRIAL_FIELDS = ['id', 'kind', 'label', 'status', 'reason', 'start_ns', 'end_ns', 'count',
                'duration_s', 'dx_m', 'dy_m', 'dz_m', 'horizontal_error_m',
                'distance_to_baseline_m', 'angle_to_baseline_deg',
                'position_rms_m', 'orientation_rms_deg', 'drift_speed_mps',
                'first_to_last_m', 'max_gap_s']


def atomic_text(path, text):
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(text, encoding='utf-8')
    os.replace(temporary, path)


def json_text(value):
    return json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n'


def number(value, scale=1):
    return '—' if value is None else f'{value * scale:.3f}'


def cell(value):
    return str(value).replace('|', '\\|').replace('\n', ' ').replace('\r', ' ')


def generate_report(root):
    metadata = json.loads((root / 'session.json').read_text(encoding='utf-8'))
    windows = [json.loads(line) for line in (root / 'windows.jsonl').read_text(encoding='utf-8').splitlines()
               if line.strip()]
    state = json.loads((root / 'state.json').read_text(encoding='utf-8'))
    summary = {**summarize(windows), 'session': metadata, 'stream': state}
    atomic_text(root / 'summary.json', json_text(summary))
    enriched = {w['id']: w for w in summary['returns']}
    temporary = root / 'trials.csv.tmp'
    with temporary.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=TRIAL_FIELDS, extrasaction='ignore')
        writer.writeheader()
        for w in windows:
            row = dict(enriched.get(w['id'], w))
            if 'delta_m' in row:
                row.update(zip(('dx_m', 'dy_m', 'dz_m'), row['delta_m']))
            writer.writerow(row)
    os.replace(temporary, root / 'trials.csv')
    lines = ['# 重复回位测试报告', '',
             '> 这是同一坐标系内、人工确认回到同一物理位置和朝向后的回位偏差；不是外部真值精度或重定位成功率。', '',
             f"- 话题：`{metadata.get('resolved_topic', metadata['topic'])}`；消息：`nav_msgs/msg/Odometry`。",
             f"- 坐标系：`{cell(state.get('frames'))}`；流状态：**{cell(state['status'])}**。",
             f"- 收到 {state['received']} 条回调，重复时间戳 {state['duplicates']} 条（未重复计入统计）。",
             f"- 完成回位 {summary['return_count']} 次；拒绝或取消 {summary['rejected_or_cancelled_count']} 个窗口。", '']
    if state.get('fault'):
        lines += [f"**流异常：{cell(state['fault'])}。异常前结果保留；本会话不可继续比较。**", '']
    if summary['baseline']:
        b = summary['baseline']
        lines += [f"基准窗口：{b['count']} 条、{b['duration_s']:.3f} s；"
                  f"窗口内位置 RMS {b['position_rms_m'] * 1000:.3f} mm，"
                  f"线性漂移速度 {b['drift_speed_mps'] * 1000:.3f} mm/s。", '']
    else:
        lines += ['**尚无有效基准，不能计算回位偏差。**', '']
    metrics = summary['metrics']
    if metrics:
        lines += ['## 汇总', '', '| 指标 | 数值 |', '|---|---:|',
                  f"| 相对基准的三维偏差 RMS | {number(metrics['baseline_distance_rms_m'], 1000)} mm |",
                  f"| 相对基准的三维偏差最大值 | {number(metrics['baseline_distance_max_m'], 1000)} mm |",
                  f"| 相对基准的三维偏差 P95 | {number(metrics['baseline_distance_p95_m'], 1000)} mm |",
                  f"| 相对基准的姿态差 RMS | {number(metrics['baseline_angle_rms_deg'])} ° |",
                  f"| 回位均值相对回位质心的径向 RMS | {number(metrics['repeatability_radial_rms_m'], 1000)} mm |", '']
        if metrics['return_axis_sample_std_m']:
            lines += ['回位均值 XYZ 样本标准差：' + ', '.join(number(v, 1000) for v in
                       metrics['return_axis_sample_std_m']) + ' mm。', '']
    lines += ['## 图片报告', '',
              '退出采集后或执行 `report` 命令时生成 `report.png`，包括全程轨迹（含窗口外消息）。',
              '采集中的文字统计会持续更新，图片不实时刷新；若绘图失败，以终端提示为准。', '',
              '![全程轨迹与重复回位统计](report.png)', '',
              '## 每次回位', '',
              '| ID / 标签 | dx / dy / dz (mm) | 三维偏差 (mm) | 姿态差 (°) | 窗口位置 RMS (mm) | 漂移速度 (mm/s) |',
              '|---|---|---:|---:|---:|---:|']
    for w in summary['returns']:
        delta = ' / '.join(number(v, 1000) for v in w['delta_m'])
        lines.append(f"| {w['id']} / {cell(w['label'])} | {delta} | "
                     f"{number(w['distance_to_baseline_m'], 1000)} | {number(w['angle_to_baseline_deg'])} | "
                     f"{number(w['position_rms_m'], 1000)} | {number(w['drift_speed_mps'], 1000)} |")
    failed = [w for w in windows if w['status'] != 'complete']
    if failed:
        lines += ['', '## 未纳入统计的窗口', '']
        lines += [f"- {w['id']} / {cell(w['label'])}：{w['status']}，{cell(w['reason'])}，{w['count']} 条。"
                  for w in failed]
    lines += ['', '## 统计口径', '',
              '- 基准和每次回位分别对窗口内消息等权求位置均值；高频消息不是独立回位次数。',
              '- 回位三维偏差 = 回位均值到基准均值的欧氏距离；RMS / 最大值 / P95 按回位窗口统计。',
              '- P95 为排序后的线性插值分位数，次数较少时仅供描述，不代表置信界限。',
              '- 重复性径向 RMS 以各次回位均值的质心为中心，不含初始基准；至少两次回位才报告。',
              '- XYZ 标准差使用 n−1 分母。窗口位置 RMS 含抖动和窗口内漂移，不是去趋势噪声。',
              '- 漂移速度为位置对消息时间的逐轴最小二乘斜率的模，不读取 twist，也不假设速度坐标系。',
              '- 四元数先归一化、同号对齐后求分量均值；姿态差为最短三维旋转角，不是欧拉角逐轴差。',
              '- 用消息时间控制窗口长度，回放加速或暂停不改变统计时长；不做轨迹对齐、缩放或自动静止筛选。',
              '- 时间回退、frame_id / child_frame_id 改变、无效位姿会终止会话；不能检测同名坐标系的静默重置。',
              '- 人工复位误差和底座重复性会进入结果。没有外部真值，不能称为绝对精度、ATE 或 RPE。', '']
    atomic_text(root / 'report.md', '\n'.join(lines))
    return summary


class Recorder:
    def __init__(self, root, metadata, session):
        self.root = root
        self.session = session
        root.mkdir(parents=True, exist_ok=False)
        atomic_text(root / 'session.json', json_text(metadata))
        self.raw_stream = (root / 'odometry.csv').open('w', newline='', encoding='utf-8')
        self.raw = csv.writer(self.raw_stream)
        self.raw.writerow(RAW_FIELDS)
        self.window_stream = (root / 'windows.jsonl').open('w', encoding='utf-8')
        self.event_stream = (root / 'events.jsonl').open('w', encoding='utf-8')
        self.status = 'recording'
        self.last_flush = time.monotonic()
        self.save()

    def event(self, event_name, **values):
        self.event_stream.write(json.dumps({'utc': datetime.now(timezone.utc).isoformat(),
                                           'event': event_name, **values}, ensure_ascii=False, allow_nan=False) + '\n')
        self.event_stream.flush()

    def save(self):
        self.raw_stream.flush()
        self.window_stream.flush()
        atomic_text(self.root / 'state.json', json_text({
            'status': self.status, 'fault': self.session.fault, 'frames': self.session.frames,
            'received': self.session.received, 'duplicates': self.session.duplicates,
        }))
        return generate_report(self.root)

    def completed(self, result):
        if result is None:
            return
        self.window_stream.write(json.dumps(result, ensure_ascii=False, allow_nan=False) + '\n')
        self.event('window_finished', id=result['id'], status=result['status'], reason=result['reason'])
        summary = self.save()
        if result['status'] != 'complete':
            print(f"窗口 {result['id']} {result['status']}：{result['reason']}", flush=True)
        elif result['kind'] == 'baseline':
            print(f"基准完成：{result['count']} 条，位置 RMS {result['position_rms_m'] * 1000:.3f} mm，"
                  f"漂移速度 {result['drift_speed_mps'] * 1000:.3f} mm/s", flush=True)
        else:
            w = summary['returns'][-1]
            print(f"回位 {w['label'] or w['id']}：偏差 {w['distance_to_baseline_m'] * 1000:.3f} mm，"
                  f"姿态差 {w['angle_to_baseline_deg']:.3f} °，"
                  f"窗口漂移速度 {w['drift_speed_mps'] * 1000:.3f} mm/s", flush=True)

    def on_sample(self, sample):
        old_fault = self.session.fault
        accepted, window_id, result = self.session.feed(sample)
        if accepted:
            self.raw.writerow([sample.stamp_ns, time.monotonic_ns(), sample.frame_id,
                               sample.child_frame_id, *sample.position, *sample.quaternion,
                               window_id if window_id is not None else ''])
        self.completed(result)
        if self.session.fault and not old_fault:
            self.status = 'fault'
            self.event('stream_fault', reason=self.session.fault)
            self.save()

    def invalid(self, reason):
        self.session.received += 1
        self.completed(self.session.fail(reason))
        self.status = 'fault'
        self.event('stream_fault', reason=reason)
        self.save()

    def command(self, text):
        command, _, label = text.strip().partition(' ')
        if not command:
            return True
        if command == 'q':
            return False
        if command in ('b', 's'):
            kind = 'baseline' if command == 'b' else 'return'
            try:
                window_id = self.session.arm(kind, label.strip())
            except ValueError as error:
                print(f'无法采样：{error}', flush=True)
            else:
                self.event('window_armed', id=window_id, kind=kind, label=label.strip())
                print(f"窗口 {window_id} 已准备；从下一条消息开始采样 "
                      f"{self.session.duration_ns * 1e-9:g} 秒（消息时间）。请保持实际位置和朝向不变。", flush=True)
        elif command == 'c':
            if self.session.active:
                self.completed(self.session.finish('cancelled', 'operator cancelled'))
            else:
                print('没有正在采样的窗口。', flush=True)
        elif command == 'p':
            self.save()
            print(f"已接收 {self.session.received} 条，完成回位 {summarize(self.session.windows)['return_count']} 次，"
                  f"活动窗口 {self.session.active['id'] if self.session.active else '无'}", flush=True)
        else:
            print(HELP, flush=True)
        return True

    def close(self, failed=False):
        self.completed(self.session.finish('cancelled', 'collector stopped before window completed'))
        self.status = 'fault' if self.session.fault or failed else 'stopped'
        self.event('collector_stopped', status=self.status)
        self.save()
        self.raw_stream.close()
        self.window_stream.close()
        self.event_stream.close()


def generate_image(root, summary):
    """Run after DDS shutdown, or explicitly offline; never in a callback/save."""
    try:
        from repeatability_plot import render_report
        path = render_report(root, summary)
    except Exception as error:
        # Plotting is optional for preserving a measurement, not for report success.
        print(f'图片报告生成失败：{error}。CSV / JSON / 文字结果已保存；'
              '若目录已有 report.png，该图片未更新。修复后执行 report 重生成。',
              file=sys.stderr, flush=True)
        return False
    print(f'图片报告：{path}', flush=True)
    return True


HELP = '命令（输入后回车）：b [标签] 采基准；s [标签] 采回位；c 取消当前窗口；p 状态；h 帮助；q 保存退出。'


def collect(args, ros_arguments):
    session = Session(args.duration, args.min_samples, args.max_gap)
    # Delay ROS imports so --help, unit tests and report regeneration work without ROS.
    try:
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.executors import ExternalShutdownException
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    except ImportError as error:
        raise ValueError('采集需要 ROS 2 Python 环境，请先 source /opt/ros/<发行版>/setup.bash') from error
    root = Path(args.output).expanduser().resolve()
    rclpy.init(args=ros_arguments)
    node = None
    recorder = None
    failed = True
    try:
        node = rclpy.create_node('openvins_repeatability')
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=args.depth,
                         reliability=ReliabilityPolicy.RELIABLE if args.reliable else ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        recorder = Recorder(root, {
            'schema_version': 1, 'created_utc': datetime.now(timezone.utc).isoformat(),
            'topic': args.topic, 'resolved_topic': node.resolve_topic_name(args.topic),
            'duration_s': args.duration, 'min_samples': args.min_samples,
            'max_gap_s': args.max_gap, 'qos_depth': args.depth,
            'reliability': 'reliable' if args.reliable else 'best_effort',
            'time_basis': 'Odometry.header.stamp',
        }, session)

        def callback(message):
            try:
                p = message.pose.pose.position
                q = message.pose.pose.orientation
                sample = Sample(message.header.stamp.sec * 10**9 + message.header.stamp.nanosec,
                                message.header.frame_id, message.child_frame_id,
                                (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
            except ValueError as error:
                recorder.invalid(f'invalid odometry: {error}')
                return
            recorder.on_sample(sample)

        subscription = node.create_subscription(Odometry, args.topic, callback, qos)
        print(f'订阅 {node.resolve_topic_name(args.topic)}；输出：{root}\n{HELP}', flush=True)
        print('第一次 b 采基准；每次实际回到同一物理位置和朝向后 s 采回位。不会自动判断真实回位。', flush=True)
        reminder = time.monotonic()
        running = True
        while running and rclpy.ok() and not session.fault:
            rclpy.spin_once(node, timeout_sec=0.02)
            if select.select([sys.stdin], [], [], 0)[0]:
                text = sys.stdin.readline()
                running = bool(text) and recorder.command(text)
            now = time.monotonic()
            if now - recorder.last_flush >= 1:
                recorder.raw_stream.flush()
                recorder.last_flush = now
            if now - reminder >= 5:
                if not session.received:
                    print('仍未收到里程计：请检查话题、ROS_DOMAIN_ID、网络和发布端。', flush=True)
                elif session.active:
                    print(f"窗口 {session.active['id']}：已采 {len(session.active['samples'])} 条；"
                          '等待消息时间覆盖窗口（暂停回放时不会按墙钟结束）。', flush=True)
                reminder = now
        if session.fault:
            print(f'会话停止：{session.fault}。请用新输出目录开始，不跨重置合并。', file=sys.stderr, flush=True)
        failed = bool(session.fault)
        exit_code = 2 if session.fault else 0
    except (KeyboardInterrupt, ExternalShutdownException):
        failed = False
        exit_code = 0
    finally:
        try:
            if recorder:
                recorder.close(failed)
                print(f'已保存：{root / "report.md"}', flush=True)
        finally:
            if node:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        if recorder:
            if not generate_image(root, generate_report(root)):
                exit_code = 2
    return exit_code


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    subs = result.add_subparsers(dest='action', required=True)
    live = subs.add_parser('collect', help='subscribe to Odometry; live or bag playback')
    live.add_argument('--topic', default='/ov_msckf/odomimu')
    live.add_argument('--output', default='repeatability-' + datetime.now().strftime('%Y%m%d-%H%M%S-%f'),
                      help='new output directory; existing paths are never overwritten')
    live.add_argument('--duration', type=float, default=3.0, help='window duration in message seconds (default 3)')
    live.add_argument('--min-samples', type=int, default=20)
    live.add_argument('--max-gap', type=float, default=0.25, help='maximum timestamp gap within a window, seconds')
    live.add_argument('--depth', type=int, default=1000, help='subscription QoS depth')
    live.add_argument('--reliable', action='store_true', help='request reliable QoS (requires a reliable publisher)')
    report = subs.add_parser('report', help='regenerate PNG and aggregate reports without ROS from a saved session')
    report.add_argument('--input', required=True)
    return result


def main(argv=None):
    arguments = list(sys.argv[1:] if argv is None else argv)
    # ROS flags have an explicit separator; normal argparse typos must still fail.
    if '--ros-args' in arguments:
        split = arguments.index('--ros-args')
        ros_arguments = arguments[split:]
        arguments = arguments[:split]
    else:
        ros_arguments = []
    args = parser().parse_args(arguments)
    try:
        if args.action == 'collect':
            if args.depth < 1:
                raise ValueError('depth must be positive')
            return collect(args, ros_arguments)
        root = Path(args.input).expanduser().resolve()
        summary = generate_report(root)
        print(f"完成回位 {summary['return_count']} 次；报告：{root / 'report.md'}")
        return 0 if generate_image(root, summary) else 2
    except (ValueError, OSError, KeyError) as error:
        print(f'错误：{error}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
