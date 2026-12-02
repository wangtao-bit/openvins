#!/usr/bin/env python3
"""Compare queue trends on the exact 30 exposures processed before the original fault.

This is a diagnostic, not a board/1x/no-skips certificate: run check-fault-window.py too.
"""
import argparse
import csv
import json
import math
from decimal import Decimal
from itertools import dropwhile
from pathlib import Path
from statistics import median


TOL_NS = 1000  # Estimator CSV stores double seconds; always match original left exposures.
N = 30


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def stamp(row):
    return round(Decimal(row['timestamp']) * 10**9)


def increasing(values):
    return all(b > a for a, b in zip(values, values[1:]))


def summarize(rows, ids):
    deq = [float(r['dequeue_mono_s']) for r in rows]
    q = [int(r['queue_size']) for r in rows]
    wait = [float(r['queue_wait_ms']) for r in rows]
    if (not increasing(deq) or not all(map(math.isfinite, deq + wait))
            or min(q) < 0 or min(wait) < 0):
        raise ValueError('invalid queue observations or dequeue clock')
    elapsed = deq[-1] - deq[0]
    exposure = (ids[-1] - ids[0]) * 1e-9

    def blocks(values):
        return [median(values[i:i+10]) for i in (0, 10, 20)]
    return dict(input_hz=(N-1)/exposure, dequeue_hz=(N-1)/elapsed,
                excess_dequeue_time_ms=(elapsed-exposure)*1000,
                queue_first_last=[q[0], q[-1]], wait_first_last_ms=[wait[0], wait[-1]],
                queue_medians_10_frames=blocks(q), wait_medians_10_frames_ms=blocks(wait))


def compare(ids, incident, replay):
    if len(ids) < N or any(b-a <= 2*TOL_NS for a, b in zip(ids, ids[1:])):
        raise ValueError('missing, unordered or ambiguous reference exposures')
    tail = [r for r in incident if r['event'] == 'frame'][-N:]
    if len(tail) != N:
        raise ValueError('original incident profile does not contain 30 completed frames')
    first = stamp(tail[0])
    starts = [i for i, s in enumerate(ids) if abs(s - first) <= TOL_NS]
    if not starts:
        raise ValueError('original fault tail not in saved exposures')
    i = starts[0]
    original = ids[i:i+N]
    if len(original) != N or any(abs(s-stamp(r)) > TOL_NS for s, r in zip(original, tail)):
        raise ValueError('original fault tail not a contiguous part of saved exposures')
    # Ignore only an initialization preamble; refuse omissions, duplicates, reorderings
    # and unexplained trailing frames instead of shifting the comparison window.
    frames = (r for r in replay if r['event'] == 'frame')
    scored = list(dropwhile(lambda r: stamp(r) < ids[0]-TOL_NS, frames))
    if len(scored) != len(ids) or any(abs(s-stamp(r)) > TOL_NS for s, r in zip(ids, scored)):
        raise ValueError('replay does not contain the complete original FIFO exposure sequence')
    return dict(saved_pairs=len(ids), matched_zero_based_indices=[i, i+N-1],
                matched_left_ns=[original[0], original[-1]], incident=summarize(tail, original),
                replay_same_exposures=summarize(scored[i:i+N], original),
                replay_final_30=summarize(scored[-N:], ids[-N:]))


def compare_run(window, run):
    reason = (window/'complete.txt').read_text().splitlines()
    if not reason or not reason[0].startswith('stereo queue full'):
        raise ValueError('not a saved stereo queue overflow')
    ids = [int(r['left_ns']) for r in read(window/'pairs.csv')]
    return compare(ids, read(window/'frames.csv'), read(run/'frames.csv'))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('window', type=Path, help='original overflow directory with complete.txt, pairs.csv and frames.csv')
    p.add_argument('run', type=Path, help='1x replay directory with frames.csv')
    a = p.parse_args()
    try:
        print(json.dumps(compare_run(a.window, a.run), indent=2, allow_nan=False))
    except (ValueError, ArithmeticError, KeyError, OSError) as exc:
        p.exit(1, f'cannot compare queue windows: {exc}\n')
