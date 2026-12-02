#!/usr/bin/env python3
"""Compare VIO replays on the same stereo target exposures (no scale fit).

Inputs: left/right target PnP CSVs in the same static target frame, with columns
ns,rms,x,y,z,qx,qy,qz,qw (IMU poses), then two or more player-1x run directories.
Reject weak reprojections before matching; report both eyes, without rejecting
reference disagreements based on how well they agree with the estimator.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'realtime'))
from pose_frames import exposure_stamps


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def ns(table, key):
    vals = np.array([int(row[key]) for row in table], dtype=np.int64)
    if not len(vals) or np.any(np.diff(vals) <= 0):
        raise ValueError(f'{key}: empty or not strictly increasing')
    return vals


def values(table, columns):
    a = np.array([[float(row[k]) for k in columns.split()] for row in table])
    if not np.isfinite(a).all():
        raise ValueError(f'{columns}: nonfinite values')
    return a


def closest(stamps, targets, tol_ns):
    hi = np.minimum(np.searchsorted(stamps, targets), len(stamps) - 1)
    lo = np.maximum(hi - 1, 0)
    take = np.where(abs(stamps[lo] - targets) <= abs(stamps[hi] - targets), lo, hi)
    ok = abs(stamps[take] - targets) < tol_ns
    if len(np.unique(take[ok])) != np.count_nonzero(ok):
        raise ValueError('ambiguous exposure pairing')
    return take, ok


def stats(a):
    return dict(zip(('p50','p95','p99','max'), np.percentile(a, [50,95,99,100]).tolist()))


def score(poses, indices, refs, refs_ix, anchor):
    p = values(poses, 'x y z')[indices]
    q = Rotation.from_quat(values(poses, 'qx qy qz qw')[indices])
    rp = values(refs, 'x y z')[refs_ix]
    rq = Rotation.from_quat(values(refs, 'qx qy qz qw')[refs_ix])
    align = (rq[anchor] * q[anchor].inv()).mean()
    delta = align.apply(p) - rp
    pos = np.linalg.norm(delta - np.median(delta[anchor], axis=0), axis=1)[~anchor] * 1000
    rot = np.rad2deg(((align * q[~anchor]).inv() * rq[~anchor]).magnitude())
    return dict(position_mm=stats(pos), last_scored_mm=float(pos[-1]), attitude_deg=stats(rot))


def compare(left, right, runs, rms_px=.6):
    refs = [rows(left), rows(right)]
    if len(runs) < 2 or not np.isfinite(rms_px) or rms_px <= 0:
        raise ValueError('need two or more runs and a positive RMS threshold')
    for t in refs:
        ns(t, 'ns')
        if (values(t, 'rms') < 0).any():
            raise ValueError('negative reprojection RMS')
    raw_count = [len(t) for t in refs]
    refs = [[r for r in t if float(r['rms']) < rms_px] for t in refs]
    ts = [ns(t, 'ns') for t in refs]
    j, valid = closest(ts[1], ts[0], 1_000_000)
    stereo = valid.copy()
    n_stereo = int(stereo.sum())
    output = {}
    groups = []
    for run in runs:
        poses = rows(run/'pose.csv')
        if not (run/'frames.csv.publish.csv').is_file():
            raise ValueError(f'{run}: missing actual DDS write profile')
        c = np.array(exposure_stamps(run, poses, None), dtype=np.int64)
        if not len(c) or np.any(np.diff(c) <= 0):
            raise ValueError(f'{run}: invalid exposure sequence')
        # Profile stamps are epoch seconds represented as double; allow 1 us.
        i, ok = closest(c, ts[0], 1000)
        own_matches = int((stereo & ok).sum())
        valid &= ok
        sent = rows(run/'cam-stages.csv')
        published = ns(sent, 'stamp_ns')  # max(left, right) time in player-1x
        cam_ix, ok = closest(published, c, 1_000_000)
        if not ok.all():
            raise ValueError(f'{run}: no camera deadline for a pose')
        deadline = values(sent, 'deadline')[cam_ix, 0]
        dt = (ns(poses, 'stamp_ns') - c) * 1e-6
        key = str(run.resolve())
        if key in output:
            raise ValueError('duplicate run')
        output[key] = dict(pose_count=len(c), matched_reference_count=own_matches, first_pose_s=float((c[0]-published[0])*1e-9),
                           latency_ms=stats(1000*(values(poses, 'wall_monotonic')[:,0]-deadline)),
                           offset_min_last_max_ms=[float(dt.min()), float(dt[-1]), float(dt.max())])
        groups.append((key, i, poses))
    k = np.flatnonzero(valid)
    if not len(k):
        raise ValueError('no shared exposures')
    anchor = ts[0][k] < ts[0][k[0]] + 10**9
    if anchor.sum() < 2 or (~anchor).sum() < 2:
        raise ValueError('insufficient common anchor or evaluation exposures')
    idx = [k, j[k]]
    for key,i,poses in groups:
        for eye in (0,1):
            output[key][f'target_eye{eye}'] = score(poses, i[k], refs[eye], idx[eye], anchor)
    lr = values(refs[0],'x y z')[k] - values(refs[1],'x y z')[j[k]]
    return dict(reference_rows=raw_count, reference_below_rms=[len(t) for t in refs], max_rms_px=rms_px,
                synchronized_references=n_stereo, common_anchor=int(anchor.sum()), common_evaluation=int((~anchor).sum()),
                first_anchor_ns=int(ts[0][k[0]]), last_reference_ns=int(ts[0][k[-1]]),
                stereo_reference_disagreement_mm=stats(np.linalg.norm(lr,axis=1)*1000), runs=output)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('left', type=Path); ap.add_argument('right', type=Path)
    ap.add_argument('runs', type=Path, nargs='+'); args = ap.parse_args()
    if len(args.runs) < 2:
        ap.error('provide at least two replays')
    print(json.dumps(compare(args.left, args.right, args.runs), indent=2, allow_nan=False))
