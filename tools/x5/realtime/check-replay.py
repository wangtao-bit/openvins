"""Acceptance for the original X5 drift-01 only; no timescale, alignment fit or truth injection."""
import csv
import json
import re
import sys
from pathlib import Path
import numpy as np

run = Path(sys.argv[1])
with (run / 'pose.csv').open() as file:
    rows = list(csv.DictReader(file))
if not rows:
    sys.exit('FAIL: no pose')
t = np.array([(int(row['stamp_ns']) - 1795961381651961344) * 1e-9 - 0.006573223766683388 for row in rows])
xyz = np.array([[float(row[axis]) for axis in 'xyz'] for row in rows])
tail = xyz[t >= 24.0]
if not len(tail):
    sys.exit('FAIL: no stationary tail')
static = np.linalg.norm(tail - tail[0], axis=1)
a, b = [np.array([np.interp(s, t, column) for column in xyz.T]) for s in (2.50001971, 5.60000870)]
latency = np.array([float(row['wall_monotonic']) for row in rows]) - float((run / 'epoch').read_text()) - t
s = (run / 'node.log').read_text()
stats = dict(re.findall(r'\b(imu_rx|max_imu_gap_ms|frames_done|queue_peak)=([\d.]+)', s))
metrics = dict(first_s=t[0], last_s=t[-1], poses=len(t), early_m=float(np.linalg.norm(b-a)),
               checker_m=1.02546727, static_peak_mm=1000*max(static), static_end_mm=1000*static[-1],
               p95_latency_ms=1000*np.percentile(latency, 95), **stats)
checks = dict(correct_motion=abs(metrics['early_m']-metrics['checker_m'])<=0.05, static=max(static)<=.05,
              coverage=t[0]<=2.55 and t[-1]>=59.8 and all(np.diff(t)>0), valid=np.isfinite(xyz).all(),
              realtime=0<=metrics['p95_latency_ms']<=500, imu=stats.get('imu_rx')=='24008',
              queues=int(stats.get('frames_done','0'))>=700 and 0<int(stats.get('queue_peak','24'))<24,
              imu_gap=0<float(stats.get('max_imu_gap_ms','inf'))<10, no_fault='stopping estimator output' not in s)
print(json.dumps({'metrics':metrics,'checks':{k:bool(v) for k,v in checks.items()}},indent=2));sys.exit(0 if all(checks.values()) else 1)
