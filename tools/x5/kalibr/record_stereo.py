"""Save stereo calibration views only after matching the camera header stamps."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import time


def capture_pairs(folder, start, duration, min_interval_ns=250_000_000, joint=False):
    import cv2
    import numpy as np
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    cv2.setNumThreads(1)
    directories = [folder / 'cam0', folder / 'cam1']
    for directory in directories:
        directory.mkdir()
    buffers = [deque(maxlen=8), deque(maxlen=8)]
    rclpy.init()
    node = rclpy.create_node('kalibr_stereo_pairs')
    due = 0
    previous = 0
    saved = 0
    largest_gap = 0
    pending = deque()
    busy_drops = 0
    received = [0, 0]

    def write_pair(pair):
        for directory, (stamp, msg) in zip(directories, pair):
            if (msg.width, msg.height) != (1280, 640):
                raise ValueError(f'Unexpected camera geometry: {msg.width}x{msg.height}')
            if msg.encoding in ('mono8', '8UC1'):
                gray = np.ndarray((msg.height, msg.width), np.uint8, msg.data, strides=(msg.step, 1))
            elif msg.encoding == 'bgr8':
                bgr = np.ndarray((msg.height, msg.width, 3), np.uint8, msg.data, strides=(msg.step, 3, 1))
                gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            else:
                raise ValueError(f'Unexpected camera encoding: {msg.encoding}')
            ext = 'bmp' if joint else 'png'
            options = [] if joint else [cv2.IMWRITE_PNG_COMPRESSION, 1]
            if not cv2.imwrite(str(directory / f'{stamp}.{ext}'), gray, options):
                raise OSError('Could not save stereo pair')

    def receive(index, msg):
        nonlocal previous, due, saved, largest_gap, busy_drops
        if not start <= time.monotonic() < start + duration:
            return
        received[index] += 1
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if stamp <= 0 or (not joint and stamp < previous + min_interval_ns):
            return
        buffers[index].append((stamp, msg))
        while all(buffers):
            delta = buffers[0][0][0] - buffers[1][0][0]
            if abs(delta) > 1_000_000:
                buffers[0 if delta < 0 else 1].popleft()
                continue
            pair = [q.popleft() for q in buffers]
            left_stamp = pair[0][0]
            if joint and left_stamp < due:
                continue
            while pending and pending[0].done():
                pending.popleft().result()
            if len(pending) >= (6 if joint else 1):
                busy_drops += 1
                continue
            if not joint and previous and left_stamp < previous + min_interval_ns:
                continue
            pending.append(writer.submit(write_pair, pair))
            if previous:
                largest_gap = max(largest_gap, left_stamp - previous)
            if joint:
                period = 83_333_333  # 12 Hz, sampled on the 30 Hz trigger grid
                due = left_stamp + period if not due else due + ((left_stamp - due) // period + 1) * period
            previous = left_stamp
            saved += 1
            for q in buffers:
                q.clear()

    try:
        with ThreadPoolExecutor(max_workers=1) as writer:
            qos = QoSProfile(depth=8, reliability=ReliabilityPolicy.RELIABLE)
            for index, side in enumerate(('left', 'right')):
                node.create_subscription(Image, f'/image_{side}_raw', lambda m, i=index: receive(i, m), qos)
            next_report = start + 10
            while time.monotonic() < start + duration:
                rclpy.spin_once(node, timeout_sec=0.1)
                if time.monotonic() >= next_report:
                    print(f'Received left/right {received[0]}/{received[1]}, queued pairs {saved}, writer busy drops {busy_drops}', flush=True)
                    next_report += 10
            while pending:
                pending.popleft().result()
        if saved < 2:
            raise RuntimeError(f'Received left/right {received[0]}/{received[1]}, saved {saved} pairs (1 ms tolerance)')
        print(f'Saved {saved} stereo pairs, tolerance 1 ms, max pair interval {largest_gap/1e6:.1f} ms', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
