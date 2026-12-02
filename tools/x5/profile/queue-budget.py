#!/usr/bin/env python3
"""Explain an unmodified FIFO schedule from paired frame and stage profiles.

The overlap estimate is counterfactual: move only replenishment into the gap
following the preceding track merge, preserving all other old stage timings.
Do not use it as a benchmark of a pipelined build or as a lower bound.
"""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def analyze(frames, stages, n=30, target_hz=30.):
    if n < 2 or not math.isfinite(target_hz) or target_hz <= 0:
        raise ValueError('need >=2 frames and a positive finite target frequency')
    frames = [r for r in frames if r['event'] == 'frame'][-n:]
    if len(frames) != n:
        raise ValueError('not enough processed frames')
    ts = [float(r['timestamp']) for r in frames]
    dq = [float(r['dequeue_mono_s']) for r in frames]
    if any(not math.isfinite(v) for v in ts+dq) or any(b <= a for seq in (ts, dq) for a,b in zip(seq,seq[1:])):
        raise ValueError('frame timestamps or dequeue times not strictly increasing')
    marks = {t: {} for t in ts}
    for r in stages:
        t, name = float(r['timestamp']), r['stage']
        if t not in marks or name not in ('track_merge', 'replenish'):
            continue
        a, b = (float(r[k]) for k in ('start_mono_s', 'end_mono_s'))
        if not (math.isfinite(a) and math.isfinite(b) and b >= a) or name in marks[t]:
            raise ValueError('invalid or duplicate stage span')
        marks[t][name] = (a, b)
    hidden = []
    for a,b in zip(ts, ts[1:]):
        if 'track_merge' not in marks[a] or 'replenish' not in marks[b]:
            raise ValueError('missing paired stage evidence')
        end = marks[a]['track_merge'][1]
        start, stop = marks[b]['replenish']
        if start < end:
            raise ValueError('replenish already overlaps prior merge: not a serial baseline')
        hidden.append(min(stop-start, start-end)*1000.)
    service = 1000.*(dq[-1]-dq[0])/(n-1)
    budget = 1000./target_hz
    return dict(frames=n, transitions=n-1, input_hz=(n-1)/(ts[-1]-ts[0]), dequeue_hz=1000./service,
                first_last_queue=[int(frames[i]['queue_size']) for i in (0,-1)],
                first_last_wait_ms=[float(frames[i]['queue_wait_ms']) for i in (0,-1)],
                dequeue_interval_mean_ms=service, budget_ms=budget,
                original_schedule_model=dict(replenish_overlap_mean_ms=mean(hidden),
                    remaining_mean_ms=service-mean(hidden), excess_over_budget_ms=service-mean(hidden)-budget))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('frames', type=Path); ap.add_argument('--last', type=int, default=30)
    ap.add_argument('--target-hz', type=float, default=30.)
    a = ap.parse_args()
    print(json.dumps(analyze(read(a.frames), read(Path(str(a.frames)+'.stages.csv')), a.last, a.target_hz), indent=2, allow_nan=False))
