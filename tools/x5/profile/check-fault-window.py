#!/usr/bin/env python3
"""Score the original frames of a fault window replayed after a stationary preamble."""
import argparse
import csv
import json
import re
from pathlib import Path

import numpy as np
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'realtime'))
from console_stats import shutdown_counts, stopped_on_fault
from pose_frames import exposure_stamps


def records(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def sends(path):
    with path.open() as stream:
        rows = list(csv.reader(stream))
    return (np.array([int(r[0]) for r in rows], dtype=np.int64),
            np.array([float(r[1]) * 1000 for r in rows]))


def source_timing(late_ms, period_ms):
    # publish() return minus the original 1x deadline on the player clock.
    if not len(late_ms) or not np.isfinite(late_ms).all() or np.min(late_ms) < 0:
        return dict(passed=False, p95_ms=None, max_ms=None, period_ms=period_ms)
    p95 = float(np.percentile(late_ms, 95))
    return dict(passed=p95 < period_ms, p95_ms=p95, max_ms=float(max(late_ms)), period_ms=period_ms)


def imu_checks(original, first_cam, last_cam, sent, late, received):
    if len(original) < 2 or np.any(np.diff(original) <= 0):
        raise ValueError('missing or unordered reference IMU')
    # The 400 Hz window builder retains *all* original rows from first_left
    # minus one nominal IMU period through the saved tail, after a synthetic lead-in.
    real = original[original >= first_cam - 2_500_000]
    if len(real) < 2 or real[0] > first_cam or real[-1] < last_cam:
        raise ValueError('reference IMU does not bracket the real camera window')
    at = sent >= real[0]
    return dict(sent=len(sent), received=received, real_expected=len(real), real_sent=int(at.sum()),
                real_stamps_complete=bool(np.array_equal(sent[at], real)),
                ordered=bool(len(sent) and np.all(np.diff(sent // 1000) > 0)),  # PX4 sends microseconds
                all_received=(received == len(sent) and received > 0),
                source=source_timing(late[at], float(np.median(np.diff(real))) * 1e-6))


def tail_schedule(frames):
    tail = frames[-30:]
    if len(tail) < 2:
        return None
    dt = np.diff([float(r['timestamp']) for r in tail]); dq = np.diff([float(r['dequeue_mono_s']) for r in tail])
    if not (np.isfinite(dt).all() and np.isfinite(dq).all() and (dt > 0).all() and (dq > 0).all()):
        raise ValueError('invalid dequeue or camera timeline')
    return dict(frames=len(tail), input_hz=1 / float(dt.mean()), dequeue_hz=1 / float(dq.mean()),
                queue_first_last=[int(r['queue_size']) for r in (tail[0], tail[-1])],
                wait_first_last_ms=[float(r['queue_wait_ms']) for r in (tail[0], tail[-1])])


def audit(window, run, offset_s):
    pairs = records(window / 'pairs.csv')
    stamps = np.array([int(row['left_ns']) for row in pairs], dtype=np.int64)
    right = np.array([int(row['right_ns']) for row in pairs], dtype=np.int64)
    sent, cam_late = sends(run / 'cam-send.csv')
    if len(stamps) < 2 or not len(sent) or np.any(np.diff(stamps) <= 0) or np.any(np.diff(right) <= 0):
        raise ValueError('missing or unordered reference frames')
    epoch = float((run / 'epoch').read_text())
    tolerance_ns = 1000  # OpenVINS converts timestamps to double seconds.
    offset_ns = None if offset_s is None else round(offset_s * 1e9)
    pose = records(run / 'pose.csv')
    pose_stamp = np.array(exposure_stamps(run, pose, offset_ns), dtype=np.int64)
    in_window = pose_stamp >= stamps[0] - tolerance_ns
    scored = pose_stamp[in_window]
    wall = np.array([float(row['wall_monotonic']) for row in pose])[in_window]
    # Python logs the later eye's stamp; native logs the left stamp. Both schedule
    # the pair on the later exposure. Never apply a relaxed tolerance to pose IDs.
    python_sender = (run / 'cam-stages.csv').exists()
    sender_stamps = np.maximum(stamps, right) if python_sender else stamps
    # The stationary preamble repeats pair 0, so its L/R skew is known as well.
    first_left = int(sent[0]) - (max(0, int(right[0]) - int(stamps[0])) if python_sender else 0)
    latency = (wall - epoch - (scored - first_left) * 1e-9) * 1000
    frames = [row for row in records(run / 'frames.csv') if row['event'] == 'frame']
    frame_stamp = np.array([round(float(row['timestamp']) * 1e9) for row in frames], dtype=np.int64)

    def matches(actual, expected=stamps, tol=tolerance_ns):
        actual = actual[actual >= expected[0] - tol]
        return bool(len(actual) == len(expected) and np.all(np.abs(actual - expected) <= tol))

    log = (run / 'node.log').read_text(errors='replace')
    counts = shutdown_counts(log)
    no_skips = all(counts.get(k) == '0' for k in ('rate_skips', 'skew_skips', 'overload_skips_total'))
    imu_sent, imu_late = sends(run / 'imu-send.csv')
    imu = imu_checks(np.array([int(r['stamp_ns']) for r in records(window / 'imu0.csv')], dtype=np.int64),
                     stamps[0], stamps[-1], imu_sent, imu_late, int(counts.get('imu_rx', -1)))
    source = source_timing(cam_late[sent >= sender_stamps[0]], float(np.median(np.diff(stamps))) * 1e-6)
    profile_writes = (run / 'frames.csv.publish.csv').is_file()
    # A historical fixed-clock executable had neither publish stamps nor a DDS
    # writer log. Explicit offset permits retrospective scoring, not certification.
    legacy = offset_s is not None and bool(frames) and 'pose_stamp_ns' not in frames[0]
    return dict(imu=imu, camera_source=source, tail_schedule=tail_schedule(
                    [r for r,t in zip(frames, frame_stamp) if t >= stamps[0] - tolerance_ns]),
                dds_write_evidence=profile_writes and bool(frames) and 'pose_stamp_ns' in frames[0], legacy_fixed_clock=legacy,
                latency_valid=bool(len(latency) and np.isfinite(latency).all() and (latency >= 0).all()),
                last_pose_latency_ms=float(latency[-1]) if len(latency) else None,
                no_fault=bool(counts) and not stopped_on_fault(log), no_skips=no_skips,
                expected=len(stamps), poses=len(scored), sender_complete=matches(sent, sender_stamps, 0),
                fifo_complete=matches(frame_stamp), pose_complete=matches(scored),
                pose_latency_p95_ms=float(np.percentile(latency, 95)) if len(latency) else None,
                camera_to_imu_offset_s=offset_s)


def passes(result, limit_ms):
    imu = result['imu']
    return bool(all(result[k] for k in ('no_fault', 'no_skips', 'sender_complete', 'fifo_complete', 'pose_complete', 'latency_valid'))
                and (result['dds_write_evidence'] or result['legacy_fixed_clock'])
                and all(imu[k] for k in ('ordered', 'all_received', 'real_stamps_complete'))
                and imu['source']['passed'] and result['camera_source']['passed']
                and result['pose_latency_p95_ms'] <= limit_ms and result['last_pose_latency_ms'] <= limit_ms)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('window', type=Path)
    parser.add_argument('run', type=Path)
    parser.add_argument('--camera-to-imu-offset-s', type=float,
                        help='legacy profiles only: fixed cam0 timeshift_cam_imu; omit for online calibration')
    parser.add_argument('--max-latency-ms', type=float, default=100)
    args = parser.parse_args()
    result = audit(args.window, args.run, args.camera_to_imu_offset_s)
    result['transport_and_timing_passed'] = passes(result, args.max_latency_ms)
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result['transport_and_timing_passed'] else 1)
