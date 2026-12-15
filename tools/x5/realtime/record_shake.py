"""X5 双目录制：先在内存中采集，结束后将 ROS 2 bag 保存到当前用户主目录。"""
import argparse
from collections import deque
from pathlib import Path
import shutil
import time

MIB = 1024**2
TOPICS = {
    '/image_left_raw': 'sensor_msgs/msg/Image',
    '/image_right_raw': 'sensor_msgs/msg/Image',
    '/fmu/out/sensor_combined': 'px4_msgs/msg/SensorCombined',
    '/ov_msckf/poseimu': 'geometry_msgs/msg/PoseWithCovarianceStamped',
}
LEFT, RIGHT, IMU, POSE = TOPICS


def available():
    with open('/proc/meminfo') as f:
        return next(int(line.split()[1]) * 1024 for line in f if line.startswith('MemAvailable:'))


def capture(seconds, limit, samples):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.utilities import get_message

    rclpy.init()
    node = rclpy.create_node('x5_shake_capture')
    last = {}
    used = 0
    start = None

    streams = []

    def drain():
        # Humble: take serialized samples directly. One spin_once per message
        # could not drain the 400 Hz IMU alongside both image streams on X5.
        nonlocal used
        busy = False
        for topic, cls, sub in streams:
            with sub.handle:
                for _ in range(32 if topic == IMU else 2):
                    item = sub.handle.take_message(cls, True)
                    if not item:
                        break
                    busy = True
                    last[topic] = time.monotonic()
                    if start is not None:
                        samples.append((topic, item[0], time.time_ns()))
                        used += len(item[0])
        if not busy:
            time.sleep(0.0007)

    try:
        for topic in (IMU, LEFT, RIGHT, POSE):
            cls = get_message(TOPICS[topic])
            qos = QoSProfile(depth=128, reliability=ReliabilityPolicy.BEST_EFFORT) if topic == IMU else QoSProfile(depth=16)
            sub = node.create_subscription(cls, topic, lambda _: None, qos, raw=True)
            streams.append((topic, cls, sub))
        print('等待双目、IMU 和位姿，请保持静止。')
        deadline = time.monotonic() + 8
        ready_since = None
        while True:
            drain()
            now = time.monotonic()
            missing = [k for k in TOPICS if now - last.get(k, -1) > 0.25]
            if missing:
                ready_since = None
            elif ready_since is None:
                ready_since = now
            elif now - ready_since >= 1:
                break
            if now >= deadline:
                return '四路数据未稳定：' + ', '.join(missing)
        start = time.monotonic()
        check = start
        print(f'开始录制 {seconds} 秒，前 3 秒保持静止。')
        while time.monotonic() - start < seconds:
            drain()
            now = time.monotonic()
            if used >= limit:
                return '数据量超过内存预算'
            if now >= check:
                check = now + 0.2
                if available() < 512 * MIB:
                    return '剩余内存不足'
                for topic in TOPICS:
                    if now - last[topic] > 0.5:
                        return f'{topic} 已中断超过半秒'
        return ''
    except KeyboardInterrupt:
        return '用户提前结束'
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def save(folder, samples):
    import rosbag2_py as bag

    writer = bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=str(folder), storage_id='sqlite3', max_cache_size=0),
                bag.ConverterOptions('', ''))
    for topic, typename in TOPICS.items():
        writer.create_topic(bag.TopicMetadata(name=topic, type=typename, serialization_format='cdr'))
    # Yield between frames while flushing the capture to disk.
    while samples:
        topic, data, received = samples.popleft()
        writer.write(topic, data, received)
        if len(data) > 65536:
            time.sleep(0.004)
    del writer  # Humble finalizes metadata when the writer is destroyed.


def verify(folder, seconds):
    import rosbag2_py as bag
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(folder), storage_id='sqlite3'), bag.ConverterOptions('', ''))
    types = {k: get_message(v) for k, v in TOPICS.items()}
    stamps = {k: [] for k in TOPICS}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, types[topic])
        if topic == IMU:
            stamp = msg.timestamp * 1000
        else:
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        stamps[topic].append(stamp)
    return check_stamps(stamps, seconds)


def check_stamps(stamps, seconds):
    ok = True
    for topic, seq in stamps.items():
        gaps = [(b - a) / 1e6 for a, b in zip(seq, seq[1:])]
        peak = max(gaps, default=0)
        print(f'{topic}: {len(seq)} 条，最大采样间隔 {peak:.3f} ms')
        if (not gaps or min(gaps) <= 0 or peak > (4 if topic == IMU else 50)
                or seq[-1] - seq[0] < (seconds - 0.15) * 1e9):
            ok = False
    left, right = stamps[LEFT], stamps[RIGHT]
    # The first and last trigger can straddle the recording boundary.
    if not all(stamps.values()):
        return False
    overlap = min(s[-1] for s in stamps.values()) - max(s[0] for s in stamps.values())
    print(f'四路共同覆盖 {overlap / 1e9:.3f} 秒')
    if overlap < (seconds - 0.3) * 1e9:
        ok = False
    lo, hi = max(left[0], right[0]) - 10**6, min(left[-1], right[-1]) + 10**6
    a, b = ([t for t in side if lo <= t <= hi] for side in (left, right))
    skew = max((abs(x - y) for x, y in zip(a, b)), default=0)
    print(f'共同区间左右目 {len(a)}/{len(b)} 帧，最大时间差 {skew / 1e6:.3f} ms')
    return ok and len(a) == len(b) and len(a) >= seconds * 30 - 3 and skew <= 10**6


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('seconds', type=int, nargs='?', default=12, choices=range(2, 21),
                        help='录制时长，2～20 秒，默认 12 秒')
    parser.add_argument('--check', action='store_true', help='只检查内存和主目录磁盘空间，不开始录制')
    args = parser.parse_args()
    seconds = args.seconds
    parent = Path.home()
    limit = (seconds * 50 + 16) * MIB
    shortages = []
    for name, free, required in [('可用内存', available(), limit + 768 * MIB),
                                 (f'主目录 {parent} 磁盘空间', shutil.disk_usage(parent).free, limit + 192 * MIB)]:
        if free < required:
            shortages.append(f'{name}还差 {required // MIB - free // MIB} MiB'
                             f'（现有 {free // MIB}，需要 {required // MIB} MiB）')
    if shortages:
        parser.error(f'录制 {seconds} 秒：' + '；'.join(shortages) + '。请释放对应空间或缩短录制时间。')
    if args.check:
        print(f'录制 {seconds} 秒的内存和主目录 {parent} 磁盘空间检查通过，未启动录制。')
        return
    samples = deque()
    reason = capture(seconds, limit, samples)
    if reason:
        print('录制不完整：' + reason)
    if not samples:
        raise SystemExit(1)
    name = time.strftime('shake-%Y%m%d-%H%M%S')
    folder = parent / name
    suffix = 0
    while folder.exists() or folder.is_symlink():
        suffix += 1
        folder = parent / f'{name}-{suffix}'
    print(f'采集结束，正在保存到 {folder}，请勿断电、断开 SSH 或按 Ctrl+C。')
    save(folder, samples)
    ok = verify(folder, seconds)
    print(f'录包已保存到 {folder}。如需下载，请在电脑终端执行：')
    print(f'rsync -rt --bwlimit=8192 sunrise@192.168.0.102:{folder} ~/')
    if not ok or reason:
        raise SystemExit('已保留录包，但时间连续性检查未通过。')
    print('录包时间连续性检查通过。')


if __name__ == '__main__':
    main()
