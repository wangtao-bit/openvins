"""Acceptance for the original X5 drift-01 only; no timescale, alignment fit or truth injection."""
import argparse
import csv
import json
import re
import sys
from pathlib import Path
import numpy as np
from console_stats import shutdown_counts, stopped_on_fault
from pose_frames import exposure_stamps

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('run', type=Path)
parser.add_argument('--full-rate', action='store_true',
                    help='also audit every IMU-covered drift-01 stereo timestamp; requires frames.csv and cam-send.csv')
args = parser.parse_args()
run = args.run
with (run / 'pose.csv').open() as file:
    rows = list(csv.DictReader(file))
if not rows:
    sys.exit('FAIL: no pose')
stamps = exposure_stamps(run, rows, 6573224)
t = (np.asarray(stamps, dtype=np.int64) - 1795961381651961344) * 1e-9
xyz = np.array([[float(row[axis]) for axis in 'xyz'] for row in rows])
tail = xyz[t >= 24.0]
if not len(tail):
    sys.exit('FAIL: no stationary tail')
static = np.linalg.norm(tail - tail[0], axis=1)
# These reference distances are between two observed camera frames. Never
# extrapolate a missing pose (np.interp would silently clamp to the first one).
endpoints = np.array([2.50001971, 5.60000870])
indices = np.abs(t[:, None] - endpoints).argmin(axis=0)
has_endpoints = bool(np.all(np.abs(t[indices] - endpoints) < 0.0005))
early_m = float(np.linalg.norm(xyz[indices[1]] - xyz[indices[0]])) if has_endpoints else None
latency = np.array([float(row['wall_monotonic']) for row in rows]) - float((run / 'epoch').read_text()) - t
s = (run / 'node.log').read_text()
stats = shutdown_counts(s)
metrics = dict(first_s=t[0], last_s=t[-1], poses=len(t), early_m=early_m, has_motion_endpoints=has_endpoints,
               checker_m=1.02546727, static_peak_mm=1000*max(static), static_end_mm=1000*static[-1],
               p50_latency_ms=1000*np.percentile(latency, 50), p95_latency_ms=1000*np.percentile(latency, 95),
               p99_latency_ms=1000*np.percentile(latency, 99), max_latency_ms=1000*max(latency), **stats)
checks = dict(correct_motion=has_endpoints and abs(early_m-metrics['checker_m'])<=0.05, static=max(static)<=.05,
              coverage=t[0]<=2.55 and t[-1]>=59.8 and all(np.diff(t)>0), valid=np.isfinite(xyz).all(),
              realtime=np.all(latency >= 0) and metrics['p95_latency_ms'] <= 100 and metrics['p99_latency_ms'] <= 150, imu=stats.get('imu_rx')=='24008',
              queues=int(stats.get('frames_done','0'))>=700 and 0<int(stats.get('queue_peak','24'))<24,
              imu_gap=0<float(stats.get('max_imu_gap_ms','inf'))<10, no_fault=not stopped_on_fault(s))
if args.full_rate:
    # Only the first exposure predates IMU coverage. Require the last pair too.
    with (run / 'cam-send.csv').open() as file:
        sent = [int(r[0]) for r in csv.reader(file)]
    with (run / 'frames.csv').open() as file:
        actual = [float(r['timestamp']) for r in csv.DictReader(file) if r['event'] == 'frame']
    # Sender logs the later eye; the frame profile records the left eye.
    checks['full_rate_stamps'] = (len(sent) == 707 and len(actual) == 706 and
                                 np.all(np.diff(actual) > 0) and
                                 np.all(np.abs(np.array(actual) - np.array(sent[1:]) * 1e-9) < .001))
    # Every frame after the first published pose must have an observed pose.
    covered = np.asarray(actual) - 1795961381651961344 * 1e-9
    after_init = covered[covered >= t[0] - 1e-6]
    checks['continuous_pose'] = len(t) == len(after_init) and np.all(np.abs(after_init - t) < 1e-6)
    checks['no_skips'] = all(stats.get(k) == '0' for k in ('rate_skips', 'skew_skips', 'overload_skips_total'))
print(json.dumps({'metrics':metrics,'checks':{k:bool(v) for k,v in checks.items()}},indent=2));sys.exit(0 if all(checks.values()) else 1)
