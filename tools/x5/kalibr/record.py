#!/usr/bin/env python3
"""Capture X5 images and PX4 samples in Kalibr bagcreater's folder format."""
import argparse
import csv
import math
import multiprocessing
from pathlib import Path
import shutil
import time


def capture(sensor, folder, start, duration, relay=False):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image, CompressedImage
    from px4_msgs.msg import SensorCombined

    rclpy.init()
    node = rclpy.create_node('kalibr_record_' + sensor)
    times = []
    stream = None
    if sensor == 'imu0':
        stream = (folder / 'imu0.csv').open('x')
        writer = csv.writer(stream)
        writer.writerow(['timestamp_ns', 'wx', 'wy', 'wz', 'ax', 'ay', 'az'])

        def save(msg):
            if msg.accelerometer_timestamp_relative != 0:
                raise ValueError('Gyro and accel sample times differ or accel timestamp is invalid')
            sample = [*msg.gyro_rad, *msg.accelerometer_m_s2]
            if not all(map(math.isfinite, sample)):
                raise ValueError('Invalid IMU sample')
            stamp = msg.timestamp * 1000
            check_stamp(stamp)
            writer.writerow([stamp, *sample])

        topic, msg_type = '/fmu/out/sensor_combined', SensorCombined
        qos = QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT)
    elif relay:
        directory = folder / sensor
        directory.mkdir()
        side = 'left' if sensor == 'cam0' else 'right'
        topic = f'/kalibr/{side}/compressed'
        msg_type = CompressedImage
        qos = QoSProfile(depth=16, reliability=ReliabilityPolicy.RELIABLE)

        def save(msg):
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            check_stamp(stamp)
            if msg.format != 'mono8; png compressed' or bytes(msg.data[:8]) != b'\x89PNG\r\n\x1a\n':
                raise ValueError('Expected the X5 relay PNG stream')
            (directory / f'{stamp}.png').write_bytes(msg.data)

    else:
        import cv2
        import numpy as np
        cv2.setNumThreads(1)
        directory = folder / sensor
        directory.mkdir()

        def save(msg):
            if (msg.width, msg.height, msg.encoding) != (1280, 640, 'bgr8'):
                raise ValueError('Expected the deployed 1280x640 bgr8 image configuration')
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            # Use the same 30 Hz trigger slots on both cameras to retain ~10 paired views/s.
            if ((stamp * 30 + 500_000_000) // 1_000_000_000) % 3:
                return
            check_stamp(stamp)
            bgr = np.ndarray((msg.height, msg.width, 3), np.uint8, buffer=msg.data,
                             strides=(msg.step, 3, 1))
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            if not cv2.imwrite(str(directory / f'{stamp}.png'), gray, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
                raise OSError('Image write failed')

        topic = '/image_left_raw' if sensor == 'cam0' else '/image_right_raw'
        msg_type = Image
        qos = QoSProfile(depth=8, reliability=ReliabilityPolicy.RELIABLE)

    def check_stamp(stamp):
        if stamp <= 0 or (times and stamp <= times[-1]):
            raise ValueError(f'{sensor}: zero or non-increasing timestamp')
        times.append(stamp)

    def receive(msg):
        if start <= time.monotonic() < start + duration:
            save(msg)

    try:
        node.create_subscription(msg_type, topic, receive, qos)
        while time.monotonic() < start + duration:
            rclpy.spin_once(node, timeout_sec=0.1)
        if len(times) < 2:
            raise ValueError(f'No usable data on {topic}')
        largest = max(b-a for a,b in zip(times, times[1:])) / 1e6
        print(f'{sensor}: {len(times)} samples, {len(times)/duration:.1f} Hz, max gap {largest:.2f} ms', flush=True)
        if sensor == 'imu0' and largest > 10:
            raise ValueError('IMU gap above 10 ms; repeat the recording after checking load')
    finally:
        if stream:
            stream.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--seconds', type=int, default=60)
    parser.add_argument('--mode', choices=['stereo', 'joint', 'imu'], default='joint')
    parser.add_argument('--relay', action='store_true', help='Record the X5 PNG relay on this PC')
    args = parser.parse_args()
    sensors = {'stereo': ['cam0', 'cam1'], 'joint': ['cam0', 'cam1', 'imu0'], 'imu': ['imu0']}[args.mode]
    needed = args.seconds * (20000000 if 'cam0' in sensors else 80000) + 512 * 1024**2
    if args.seconds < 1 or shutil.disk_usage(args.folder.parent).free < needed:
        parser.error('Check duration and available disk space')
    args.folder.mkdir()
    start = time.monotonic() + 5
    if args.mode == 'stereo' and not args.relay:
        from record_stereo import capture_pairs
        print(f'Recording starts in 5 seconds, duration {args.seconds}s', flush=True)
        capture_pairs(args.folder, start, args.seconds)
        raise SystemExit(0)
    workers = [multiprocessing.get_context('spawn').Process(target=capture, args=(s, args.folder, start, args.seconds, args.relay)) for s in sensors]
    for worker in workers:
        worker.start()
    print(f'Recording starts in 5 seconds, duration {args.seconds}s', flush=True)
    for worker in workers:
        worker.join()
    if any(worker.exitcode != 0 for worker in workers):
        raise SystemExit('Incomplete dataset, check sensor errors above')
