#!/usr/bin/env python3
"""Check t_imu = t_camera + offset against stationary-target poses, not VIO output.

Input CSVs: timestamp_ns,wx,wy,wz (rad/s); ns,rms,x,y,z,qx,qy,qz,qw
(target PnP, IMU-to-target orientation, rms reprojection error in pixels).
The two timestamp columns must already be on the same clock. Never integrates
across gaps or extrapolates. This offline check does not modify calibration.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def load(path, stamp, fields):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    ns = np.array([int(r[stamp]) for r in rows], dtype=np.int64)
    values = np.array([[float(r[k]) for k in fields] for r in rows], dtype=float)
    if len(ns) < 2 or np.any(np.diff(ns) <= 0) or not np.isfinite(values).all():
        raise ValueError(f'{path}: need ordered, unique stamps and finite observations')
    return ns, values


def compare(gyro_ns, w, cam_ns, q, rms, offsets_ms, *, max_gap_ms=10.1,
            min_rotation_deg=2., max_pair_s=.4, max_rms_px=.6):
    # Subtract integer epochs *before* conversion: keep the ns stamps intact.
    t = (gyro_ns - gyro_ns[0]) * 1e-9
    c = (cam_ns - gyro_ns[0]) * 1e-9
    grid = np.asarray(offsets_ms, dtype=float) * .001
    dt = np.diff(t)
    if not np.all(dt > 0) or not np.all(np.diff(c) > 0) or not len(grid) or not np.isfinite(grid).all():
        raise ValueError('invalid time axis or candidate offsets')
    gaps = np.r_[0, np.cumsum(dt > max_gap_ms * .001)]
    interval_rot = Rotation.from_rotvec(.5 * (w[:-1] + w[1:]) * dt[:, None]).as_matrix()
    total = np.empty((len(t), 3, 3)); total[0] = np.eye(3)
    for i, inc in enumerate(interval_rot):
        total[i+1] = total[i] @ inc if gaps[i] == gaps[i+1] else np.eye(3)

    def attitude(at):
        i = np.minimum(np.searchsorted(t, at, side='right') - 1, len(t) - 2)
        d = (at - t[i])[:, None]
        avg_rate = w[i] + .5 * (w[i+1] - w[i]) * d / dt[i, None]
        return Rotation.from_matrix(total[i]) * Rotation.from_rotvec(d * avg_rate)

    a, b = c[:-1], c[1:]
    # Use exactly the same intervals for every tested offset, including the prior.
    start = np.searchsorted(t, a + grid.min(), side='right') - 1
    end = np.searchsorted(t, b + grid.max(), side='left')
    covered = (start >= 0) & (end < len(t))
    valid = np.flatnonzero(covered)
    covered[valid] &= gaps[start[valid]] == gaps[end[valid]]
    measured = Rotation.from_quat(q[:-1]).inv() * Rotation.from_quat(q[1:])
    good = covered & (b-a <= max_pair_s) & (rms[:-1] < max_rms_px) & (rms[1:] < max_rms_px)
    good &= np.rad2deg(measured.magnitude()) > min_rotation_deg
    ix = np.flatnonzero(good)
    result = dict(input_intervals=len(a), covered_intervals=int(covered.sum()), used_intervals=len(ix),
                  offsets_ms=np.asarray(offsets_ms, dtype=float).tolist())
    if not len(ix):
        return dict(result, status='insufficient_intervals')
    error = np.array([np.rad2deg(((attitude(a[ix]+d).inv()*attitude(b[ix]+d)).inv()*measured[ix]).magnitude())
                      for d in grid]).T
    median = np.median(error, axis=0)
    result['median_rotation_residual_deg'] = median.tolist()
    # A long constant-rate turn gives large visual rotations but contains no
    # clock-offset information. Do not choose a delay from numerical noise.
    if np.ptp(median) < 1e-6:
        return dict(result, status='flat_profile')
    return dict(result, status='scored', lowest_median_tested_ms=float(offsets_ms[median.argmin()]))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('imu_csv', type=Path); ap.add_argument('target_csv', type=Path)
    ap.add_argument('--offsets-ms', type=float, nargs='+', required=True)
    args = ap.parse_args()
    ti, gyro = load(args.imu_csv, 'timestamp_ns', ['wx','wy','wz'])
    tc, obs = load(args.target_csv, 'ns', ['qx','qy','qz','qw','rms'])
    print(json.dumps(compare(ti, gyro, tc, obs[:,:4], obs[:,4], args.offsets_ms), indent=2, allow_nan=False))
