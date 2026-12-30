"""从 X5 经 SSH 录制左右目、IMU 和定位里程计到电脑。不启动或停止定位、相机和 IMU 数据源。按 Ctrl+C 结束录包。"""
import argparse
from contextlib import contextmanager
import os
from pathlib import Path
import select
import shlex
import shutil
import signal
import struct
import subprocess
import time

from record_shake import IMU, LEFT, MIB, POSE as ODOM, RIGHT, TOPICS as SHAKE_TOPICS

# Preserve the first three wire indices and append the full odometry CDR.
SENSORS = (LEFT, RIGHT, IMU)
TOPICS = {name: SHAKE_TOPICS[name] for name in (*SENSORS, ODOM)}
HEADER = struct.Struct('<BIq')
MAGIC = b'X5BAG03\n'
MIN_FREE = 5 * 1024 * MIB


def topics(raw):
    return [(topic + '/compressed', 'sensor_msgs/msg/CompressedImage')
            if not raw and topic in (LEFT, RIGHT) else (topic, kind)
            for topic, kind in TOPICS.items()]


@contextmanager
def open_bag(folder, streams):
    import rosbag2_py as bag

    writer = bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=str(folder), storage_id='sqlite3', max_cache_size=0,
                                   max_bagfile_size=512 * MIB), bag.ConverterOptions('', ''))
    try:
        for name, kind in streams:
            writer.create_topic(bag.TopicMetadata(name=name, type=kind, serialization_format='cdr'))
        yield writer
    finally:
        writer.close()


def read_exact(fd, size, poll):
    data = bytearray()
    while len(data) < size:
        poll()
        if not select.select([fd], [], [], 0.25)[0]:
            continue
        block = os.read(fd, size - len(data))
        if not block:
            if data:
                raise EOFError('接收中断，最后一条消息不完整')
            return None
        data.extend(block)
    return bytes(data)


def receive(fd, poll):
    while True:
        header = read_exact(fd, HEADER.size, poll)
        if header is None:
            return
        index, length, stamp = HEADER.unpack(header)
        if index >= len(TOPICS) or not 0 < length <= 2 * MIB or stamp <= 0:
            raise ValueError('消息头异常')
        payload = read_exact(fd, length, poll)
        if payload is None:
            raise EOFError('消息体缺失')
        yield index, payload, stamp


def decode_bag(source, folder):
    """Restore Image topic types for offline processing, keeping both clocks."""
    import cv2
    import numpy as np
    import rosbag2_py as bag
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import CompressedImage, Image

    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(source), storage_id='sqlite3'), bag.ConverterOptions('', ''))
    metadata = reader.get_metadata()
    expected = dict(topics(False))
    images = {name + '/compressed': name for name in (LEFT, RIGHT)}
    counts = {}
    for item in metadata.topics_with_message_count:
        info = item.topic_metadata
        if info.name not in expected:
            continue  # Ignore unrelated topics from other capture tools.
        if expected[info.name] != info.type or info.serialization_format != 'cdr':
            raise ValueError(f'非长录 JPEG 包或话题类型不符 {info.name}')
        counts[info.name] = item.message_count
    if not all(counts.get(name) for name in (*images, IMU)):
        raise ValueError('没有找到完整的双目 JPEG 和 IMU 数据')
    # Old three-stream bags must decode without inventing an odometry topic.
    reader.set_filter(bag.StorageFilter(topics=list(counts)))
    total = sum(counts.values())
    frame_count = sum(counts[name] for name in images)
    estimate = frame_count * 1280 * 640 * 1.03 + total * 512 + counts.get(ODOM, 0) * 1024
    if shutil.disk_usage(folder.parent).free < MIN_FREE + estimate:
        raise ValueError(f'解码预计需要 {estimate / 1e9:.1f} GB，另需保留 5 GiB 空间')
    print(f'解码到 {folder}，JPEG 压缩损失的像素无法恢复。')
    count = 0
    streams = [(name, kind) for name, kind in topics(True) if name != ODOM or name in counts]
    with open_bag(folder, streams) as writer:
        while reader.has_next():
            if count % 500 == 0 and shutil.disk_usage(folder.parent).free < MIN_FREE:
                raise RuntimeError('电脑剩余空间不足 5 GiB')
            name, payload, stamp = reader.read_next()
            counts[name] -= 1
            if name in images:
                msg = deserialize_message(payload, CompressedImage)
                try:
                    gray = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
                except cv2.error as exc:
                    raise ValueError(f'图像解码失败 {name} {stamp}') from exc
                if gray is None or gray.shape != (640, 1280):
                    raise ValueError(f'图像解码失败 {name} {stamp}')
                image = Image(header=msg.header, height=640, width=1280, encoding='mono8', step=1280)
                image.data.frombytes(gray.tobytes())
                payload = serialize_message(image)
                name = images[name]
            writer.write(name, payload, stamp)
            count += 1
    if count != total or any(counts.values()):
        raise ValueError(f'解码消息数不符 {count}/{total}')
    print(f'解码完成，共 {count} 条消息，目录 {folder}')


def capture(folder, raw, seconds):
    release = os.environ.get('X5_RELEASE', '/home/sunrise/xingji-releases/x5-bc09g0D2')
    ssh = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8', '-o', 'Compression=no',
           '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=3',
           os.environ.get('X5_SSH', 'sunrise@192.168.0.102')]
    command = [release + '/record-long', '_stream', 'raw' if raw else 'jpeg']
    proc = subprocess.Popen(ssh + [shlex.join(command)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                            start_new_session=True)
    start = closing = None
    deadline = time.monotonic() + 30
    stop = False
    counts = [0] * len(TOPICS)
    last_check = report = 0

    def request_stop(*_):
        nonlocal stop
        stop = True

    def poll():
        nonlocal last_check, report, closing
        now = time.monotonic()
        if now - last_check < 0.2:
            return
        last_check = now
        if start is None and now > deadline:
            raise TimeoutError('等待板端录制就绪超时')
        if closing:
            if now - closing > 20:
                raise TimeoutError('等待板端结束超时')
            return
        if stop or (seconds and start and now - start >= seconds):
            print('正在接收剩余消息并关闭录包，请勿断电。')
            proc.stdin.close()
            closing = now
            return
        if shutil.disk_usage(folder.parent).free < MIN_FREE:
            raise RuntimeError('电脑剩余空间不足 5 GiB')
        if start and now >= report:
            report = now + 10
            print(f'订阅已就绪 {now-start:.1f} 秒，已写入左/右/IMU/里程计 {counts}')

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, request_stop)
    try:
        fd = proc.stdout.fileno()
        if read_exact(fd, len(MAGIC), poll) != MAGIC:
            raise RuntimeError('板端录制未就绪，请检查 SSH 连接和两端录制工具版本')
        if stop:
            raise RuntimeError('已取消，尚未开始录制')
        streams = topics(raw)
        with open_bag(folder, streams) as writer:
            if stop:
                raise RuntimeError('已取消，尚未开始录制')
            print(f'订阅已就绪，录制左右目、IMU 和 /xingji/odomimu，收到即写入电脑 {folder}，按 Ctrl+C 停止录包。')
            print('不会启动定位或传感器。请自行启动所需数据源。')
            start = time.monotonic()
            report = start + 10
            for index, payload, stamp in receive(fd, poll):
                writer.write(streams[index][0], payload, stamp)
                counts[index] += 1
        print(f'录包已关闭 {folder}，左/右/IMU/里程计 {counts}')
        code = proc.wait(timeout=5)
        missing = [name for name, count in zip(SENSORS, counts) if not count]
        if missing:
            raise RuntimeError('缺少数据 ' + '、'.join(missing))
        if not counts[-1]:
            print(f'警告：本次未录到 {ODOM}，已保留双目和 IMU 数据。')
        if code != 0 or not closing:
            raise RuntimeError('板端提前退出或 SSH 中断')
    finally:
        proc.stdout.close()
        proc.stdin.close()
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--raw', action='store_true', help='传送未经压缩的原图，需持续超过 49 MB/s')
    parser.add_argument('--dir', type=Path, default=Path.home() / 'xingji-recordings', help='电脑保存目录')
    parser.add_argument('--seconds', type=int, help='可选，从订阅就绪起计时，含等待传感器的时间')
    parser.add_argument('--decode', type=Path, metavar='JPEG_BAG', help='离线解码为双目 Image 录包，无需连接板端')
    args = parser.parse_args()
    if args.seconds is not None and args.seconds <= 0:
        parser.error('录制时长必须为正整数')
    if args.decode and (args.raw or args.seconds or not (args.decode / 'metadata.yaml').is_file()):
        parser.error('--decode 需要完整的 JPEG 录包目录，只能与 --dir 配合使用')
    args.dir.mkdir(exist_ok=True, parents=True)
    if shutil.disk_usage(args.dir).free < MIN_FREE:
        parser.error('电脑剩余空间不足 5 GiB')
    name = (args.decode.resolve().name + '-decoded' if args.decode else
            time.strftime('long-%Y%m%d-%H%M%S') + ('-raw' if args.raw else '-jpeg'))
    folder = args.dir.resolve() / name
    if folder.exists():
        parser.error(f'录包目录已存在 {folder}')
    try:
        if args.decode:
            decode_bag(args.decode.resolve(), folder)
        else:
            capture(folder, args.raw, args.seconds)
    except (OSError, RuntimeError, ValueError, EOFError, subprocess.SubprocessError) as exc:
        raise SystemExit(f'操作未完成，已写入的数据保留。{exc}') from exc


if __name__ == '__main__':
    main()
