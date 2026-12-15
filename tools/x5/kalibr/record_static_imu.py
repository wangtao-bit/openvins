"""Record the PX4 stream used by VIO without buffering an entire night in RAM."""
import argparse
from datetime import datetime, timedelta
import json
from pathlib import Path
import shutil
from struct import Struct
import time


TOPIC = '/fmu/out/sensor_combined'
SAMPLE = Struct('<QiII6f4B')


def record(folder, seconds):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from px4_msgs.msg import SensorCombined

    if seconds <= 0 or shutil.disk_usage(folder).free < seconds * 410 * SAMPLE.size + 512 * 1024**2:
        raise ValueError('Check recording duration and free space')
    rclpy.init(args=[])
    node = rclpy.create_node('x5_static_imu')
    count = gaps = clipped = changes = 0
    start = previous = calibration = None
    last = check = time.monotonic()
    status = {}

    def receive(m):
        nonlocal start, previous, calibration, count, last, gaps, clipped, changes
        last = time.monotonic()
        if start is None:
            start = last
            now = datetime.now().astimezone()
            status.update(start=now.isoformat(), expected_end=(now + timedelta(seconds=seconds)).isoformat(),
                          topic=TOPIC, seconds=seconds, layout=SAMPLE.format)
        cal = (m.gyro_calibration_count, m.accel_calibration_count)
        gaps += int(previous is not None and not 1250 < m.timestamp - previous < 3750)
        changes += int(calibration is not None and cal != calibration)
        clipped += int(bool(m.gyro_clipping or m.accelerometer_clipping))
        stream.write(SAMPLE.pack(m.timestamp, m.accelerometer_timestamp_relative, m.gyro_integral_dt,
                                 m.accelerometer_integral_dt, *m.gyro_rad, *m.accelerometer_m_s2,
                                 m.gyro_clipping, m.accelerometer_clipping, *cal))
        previous, calibration = m.timestamp, cal
        count += 1

    def report(state):
        stream.flush()
        status.update(state=state, elapsed_s=round(last-start, 2) if start else 0,
                      samples=count, timing_breaks=gaps, clipped=clipped, calibration_changes=changes)
        path = folder / 'status.tmp'
        path.write_text(json.dumps(status, indent=2) + '\n')
        path.replace(folder / 'status.json')
        print(status, flush=True)

    qos = QoSProfile(depth=2048, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(SensorCombined, TOPIC, receive, qos)
    try:
        with (folder / 'imu.bin').open('xb', buffering=262144) as stream:
            try:
                while start is None or last - start < seconds:
                    rclpy.spin_once(node, timeout_sec=0.25)
                    now = time.monotonic()
                    if now - last > 20 or not rclpy.ok():
                        raise RuntimeError('IMU stream interrupted')
                    if count == 1 or now - check >= 10:
                        if node.count_publishers(TOPIC) > 1:
                            raise RuntimeError('Multiple SensorCombined publishers')
                        if shutil.disk_usage(folder).free < 512 * 1024**2:
                            raise RuntimeError('Low disk space')
                        report('recording')
                        check = now
                report('recorded')
            except BaseException:
                report('interrupted')
                raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--seconds', type=int, default=16 * 3600)
    args = parser.parse_args()
    record(args.folder, args.seconds)
