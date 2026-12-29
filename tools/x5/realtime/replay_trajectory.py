"""Fetch an X5 trajectory or replay a local OVTRAJ01 file in RViz."""
import argparse
import math
import os
from pathlib import Path
import re
import struct
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath


RECORD = struct.Struct('<q7d')


def fetch_latest():
    board = os.getenv('X5_SSH', 'sunrise@192.168.0.102')
    # Read both generations without moving or modifying an existing recording.
    command = (
        'cd "$HOME" && for root in xingji-bags openvins-bags; do '
        '[ -d "$root" ] || continue; '
        'find "$root" -mindepth 2 -maxdepth 2 -type f -name trajectory.bin '
        '-size +71c -printf "%T@ %h\\n"; done | sort -nr | head -1'
    )
    latest = subprocess.check_output(['ssh', board, command], text=True).strip()
    relative = latest.partition(' ')[2]
    if not re.fullmatch(r'(?:xingji-bags/xingji-run-|openvins-bags/ov-shake-)[a-zA-Z0-9]+', relative):
        raise ValueError('X5 上没有可回放的轨迹，请确认定位已初始化。')
    session = Path(relative).name
    folder = Path.home() / 'xingji-trajectories'
    folder.mkdir(exist_ok=True)
    target = folder / (session + '.bin')
    with tempfile.NamedTemporaryFile(dir=folder, delete=False) as tmp:
        temp = Path(tmp.name)
    try:
        subprocess.run(['scp', f'{board}:{relative}/trajectory.bin', str(temp)], check=True)
        temp.replace(target)
    finally:
        temp.unlink(missing_ok=True)
    return target


def load(path):
    data = path.read_bytes()
    if data[:8] != b'OVTRAJ01':
        raise ValueError('文件不是 OVTRAJ01 二进制轨迹。')
    count, tail = divmod(len(data) - 8, RECORD.size)
    if not count:
        raise ValueError('没有完整位姿，请等待定位初始化并开始输出。')
    if tail:
        print(f'忽略末尾未写完的 {tail} 字节。')
    records = list(RECORD.iter_unpack(memoryview(data)[8:8 + count * RECORD.size]))
    previous = -1
    for i, (stamp, *values) in enumerate(records):
        if stamp < previous or not all(map(math.isfinite, values)):
            raise ValueError(f'第 {i + 1} 条位姿或时间戳异常。')
        previous = stamp
    return records


def pose(record):
    msg = PoseStamped()
    msg.header.frame_id = 'global'
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(record[0], 10**9)
    p, q = msg.pose.position, msg.pose.orientation
    p.x, p.y, p.z, q.x, q.y, q.z, q.w = record[1:]
    return msg


def play(node, viewer, records, speed):
    poses = node.create_publisher(PoseStamped, 'replay/pose', 1)
    paths = node.create_publisher(RosPath, 'replay/path', 1)
    while not (paths.get_subscription_count() and poses.get_subscription_count()):
        if viewer.poll() is not None or not rclpy.ok():
            return
        time.sleep(0.1)
    # Bound the cost of publishing a growing line, not the saved trajectory.
    stride = math.ceil(len(records) / 3000)
    line = RosPath()
    start = time.monotonic()
    last_path = -1.0
    for i, record in enumerate(records):
        deadline = start + (record[0] - records[0][0]) / (speed * 1e9)
        while time.monotonic() < deadline:
            if viewer.poll() is not None or not rclpy.ok():
                return
            time.sleep(min(0.1, max(0, deadline - time.monotonic())))
        msg = pose(record)
        poses.publish(msg)
        if i % stride == 0 or i == len(records) - 1:
            line.poses.append(msg)
        if deadline - last_path >= 0.2 or i == len(records) - 1:
            line.header = msg.header
            paths.publish(line)
            last_path = deadline
    print('回放结束，关闭 RViz 窗口退出。', flush=True)
    viewer.wait()


def main():
    parser = argparse.ArgumentParser(description='在电脑 RViz 中回放 X5 定位轨迹')
    parser.add_argument('file', nargs='?', type=Path, help='本地 .bin 文件，省略则下载 X5 最近一次有效轨迹')
    parser.add_argument('--speed', type=float, default=1., help='回放倍速，默认 1')
    args = parser.parse_args()
    if not math.isfinite(args.speed) or args.speed <= 0:
        parser.error('倍速必须是正数')
    try:
        path = args.file or fetch_latest()
        records = load(path)
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        parser.error(str(error))
    duration = (records[-1][0] - records[0][0]) / 1e9
    print(f'{path}：{len(records)} 条位姿，时长 {duration:.2f} 秒，{args.speed:g} 倍速。', flush=True)
    rclpy.init(args=[])
    node = rclpy.create_node('x5_trajectory_replay', namespace='/xingji')
    config = Path(__file__).with_name('x5-replay.rviz')
    viewer = subprocess.Popen(['rviz2', '-d', str(config)])
    try:
        play(node, viewer, records, args.speed)
    except KeyboardInterrupt:
        pass
    finally:
        if viewer.poll() is None:
            viewer.terminate()
            viewer.wait()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
