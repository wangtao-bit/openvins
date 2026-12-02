#!/usr/bin/env python3
"""Audit recorded inputs separately from estimator performance (ROS 2 sqlite3 bags).

Run with the bag's ROS/px4_msgs environment sourced. This tool never fills gaps,
retimes samples, or treats recorded estimator poses as ground truth. Bag receive
minus source stamp includes transport, recorder scheduling and clock error; it
is not an isolated estimator latency measurement.
"""
import argparse
import csv
import json
import sqlite3
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def write_csv(path, columns, rows):
    with path.open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def quantiles(values):
    if not len(values):
        return None
    return dict(zip(('min', 'p50', 'p95', 'p99', 'max'),
                    map(float, np.percentile(values, (0, 50, 95, 99, 100)))))


def paired_indices(left, right, tolerance_ns):
    # Monotonic one-to-one pairing. Never reuse a right image across a gap.
    i = j = 0
    while i < len(left) and j < len(right):
        delta = left[i] - right[j]
        if abs(delta) <= tolerance_ns:
            yield i, j
            i += 1
            j += 1
        elif delta < 0:
            i += 1
        else:
            j += 1


def audit(bag, out, camera_hz, imu_hz, tolerance_ms):
    databases = sorted(bag.glob('*.db3'))
    if not databases:
        raise ValueError('no sqlite3 bag shards')
    out.mkdir(parents=True, exist_ok=False)
    topics = {}
    fields = {}
    for path in databases:
        with sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True) as con:
            for tid, name, typename in con.execute('SELECT id,name,type FROM topics'):
                if typename not in ('sensor_msgs/msg/Image', 'px4_msgs/msg/SensorCombined',
                                    'geometry_msgs/msg/PoseWithCovarianceStamped'):
                    continue
                message_class = get_message(typename)
                target = topics.setdefault(name, [])
                for mid, received, data in con.execute(
                        'SELECT id,timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp,id', (tid,)):
                    msg = deserialize_message(data, message_class)
                    row = dict(shard=path.name, message_id=mid, received_ns=received)
                    if typename == 'px4_msgs/msg/SensorCombined':
                        row.update(stamp_ns=int(msg.timestamp) * 1000,
                                   gyro_dt_us=int(msg.gyro_integral_dt), accel_dt_us=int(msg.accelerometer_integral_dt),
                                   accel_relative_us=int(msg.accelerometer_timestamp_relative),
                                   gyro_clip=int(msg.gyro_clipping), accel_clip=int(msg.accelerometer_clipping),
                                   gyro_calibration=int(msg.gyro_calibration_count), accel_calibration=int(msg.accel_calibration_count))
                        row.update(zip(('wx', 'wy', 'wz'), map(float, msg.gyro_rad)))
                        row.update(zip(('ax', 'ay', 'az'), map(float, msg.accelerometer_m_s2)))
                        row.update(omega_rad_s=float(np.linalg.norm(msg.gyro_rad)),
                                   specific_force_m_s2=float(np.linalg.norm(msg.accelerometer_m_s2)))
                    else:
                        row['stamp_ns'] = int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)
                        if typename == 'sensor_msgs/msg/Image':
                            row.update(encoding=msg.encoding, width=msg.width, height=msg.height, step=msg.step,
                                       data_bytes=len(msg.data))
                        else:
                            p, q = msg.pose.pose.position, msg.pose.pose.orientation
                            row.update(x=p.x, y=p.y, z=p.z, qx=q.x, qy=q.y, qz=q.z, qw=q.w)
                    target.append(row)
                fields[name] = typename
    if not any(topics.values()):
        raise ValueError('no supported messages')
    # One shared origin, retaining exact original integer timestamps in CSV.
    origin = min(row['stamp_ns'] for rows in topics.values() for row in rows)
    events, all_gaps, summary = [], [], {}
    for name, rows in topics.items():
        # Receive order exposes source timestamp regressions, instead of sorting them away.
        rows.sort(key=lambda r: (r['received_ns'], r['shard'], r['message_id']))
        t = np.array([r['stamp_ns'] for r in rows], dtype=np.int64)
        receive = np.array([r['received_ns'] for r in rows], dtype=np.int64)
        dt = np.diff(t) * 1e-6
        camera = fields[name] == 'sensor_msgs/msg/Image'
        imu = fields[name] == 'px4_msgs/msg/SensorCombined'
        nominal_hz = camera_hz if camera else imu_hz if imu else None
        threshold_ms = 1.5 * 1000 / camera_hz if camera else 10.0 if imu else 100.0
        gaps = []
        for i in np.flatnonzero(dt > threshold_ms):
            event = dict(topic=name, before_ns=int(t[i]), after_ns=int(t[i+1]),
                         before_s=float((t[i]-origin)*1e-9), after_s=float((t[i+1]-origin)*1e-9),
                         gap_ms=float(dt[i]), estimated_absent_samples=(max(0, round(dt[i]*nominal_hz/1000)-1)
                                                                      if nominal_hz else None))
            gaps.append(event)
            all_gaps.append(event)
        summary[name] = dict(type=fields[name], count=len(rows), first_s=float((t[0]-origin)*1e-9),
                             last_s=float((t[-1]-origin)*1e-9), duplicate_source_stamps=int(np.sum(dt == 0)),
                             source_regressions_in_receive_order=int(np.sum(dt < 0)),
                             interval_ms=quantiles(dt), receive_minus_source_ms=quantiles((receive-t)*1e-6),
                             gap_threshold_ms=threshold_ms, gap_count=len(gaps), gaps=gaps)
        if imu:
            summary[name]['clipping_samples'] = sum(bool(r['gyro_clip'] or r['accel_clip']) for r in rows)
            summary[name]['gyro_dt_us'] = quantiles([r['gyro_dt_us'] for r in rows])
            summary[name]['accel_dt_us'] = quantiles([r['accel_dt_us'] for r in rows])
            summary[name]['omega_rad_s'] = quantiles([r['omega_rad_s'] for r in rows])
            summary[name]['specific_force_m_s2'] = quantiles([r['specific_force_m_s2'] for r in rows])
            for key in ('gyro_calibration', 'accel_calibration', 'accel_relative_us'):
                summary[name][key + '_values'] = sorted(set(r[key] for r in rows))
        for row in rows:
            row['time_s'] = (row['stamp_ns']-origin)*1e-9
            row['receive_minus_source_ms'] = (row['received_ns']-row['stamp_ns'])*1e-6
        columns = list(rows[0])
        write_csv(out/(name.strip('/').replace('/', '_')+'.csv'), columns, ([r[k] for k in columns] for r in rows))
    for name, rows in topics.items():
        if fields[name] != 'geometry_msgs/msg/PoseWithCovarianceStamped':
            continue
        for before, after in zip(rows, rows[1:]):
            dt_s = (after['stamp_ns']-before['stamp_ns'])*1e-9
            delta = np.array([after[k]-before[k] for k in 'xyz'])
            events.append([after['stamp_ns'], after['time_s'], dt_s, float(np.linalg.norm(delta)),
                           float(np.linalg.norm(delta)/dt_s) if dt_s > 0 else None,
                           after['receive_minus_source_ms']])
    write_csv(out/'pose-steps.csv', ['stamp_ns','time_s','interval_s','position_step_m',
                                    'step_speed_m_s','receive_minus_source_ms'], events)
    gap_columns = ['topic','before_ns','after_ns','before_s','after_s','gap_ms','estimated_absent_samples']
    write_csv(out/'gaps.csv', gap_columns,
              ([r[k] for k in gap_columns] for r in sorted(all_gaps, key=lambda r:r['before_ns'])))
    left = topics.get('/image_left_raw', [])
    right = topics.get('/image_right_raw', [])
    matching = {}
    if left and right:
        ls = sorted(r['stamp_ns'] for r in left)
        rs = sorted(r['stamp_ns'] for r in right)
        pairs = [(ls[i], rs[j]) for i,j in paired_indices(ls,rs,round(tolerance_ms*1e6))]
        write_csv(out/'pairs.csv', ['left_ns','right_ns'], pairs)
        matching = dict(pairs=len(pairs), unmatched_left=len(left)-len(pairs), unmatched_right=len(right)-len(pairs),
                        tolerance_ms=tolerance_ms, skew_ms=quantiles([abs(l-r)*1e-6 for l,r in pairs]))
    result = dict(bag=str(bag.resolve()), origin_ns=origin, topics=summary, stereo=matching,
                  limitations=['Missing samples are never reconstructed.',
                               'Estimated absent counts describe this recording, not upstream sensor loss.',
                               'Receive minus source stamp includes clock error and recorder delay.',
                               'Recorded OpenVINS poses are not independent position ground truth.'])
    (out/'input-audit.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('out', type=Path, help='new output directory')
    parser.add_argument('--camera-hz', type=float, default=30.0)
    parser.add_argument('--imu-hz', type=float, default=400.0)
    parser.add_argument('--pair-tolerance-ms', type=float, default=1.0)
    args = parser.parse_args()
    if args.camera_hz <= 0 or args.imu_hz <= 0 or args.pair_tolerance_ms < 0:
        parser.error('frequencies must be positive and tolerance nonnegative')
    data = audit(args.bag, args.out, args.camera_hz, args.imu_hz, args.pair_tolerance_ms)
    for topic, record in data['topics'].items():
        print(topic, 'samples=', record['count'], 'gaps=', record['gap_count'],
              'max_gap_ms=', record['interval_ms']['max'])
    print('stereo:', json.dumps(data['stereo']))
    print('Saved:', str(args.out/'input-audit.json'))
