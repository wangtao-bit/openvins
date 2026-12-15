"""Estimate continuous-time PX4 noise from stationary data, with bounded memory."""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from record_static_imu import SAMPLE, TOPIC


DTYPE = np.dtype([('stamp', '<i8'), ('relative', '<i4'), ('period', '<u4', 2),
                  ('imu', '<f4', 6), ('clip', 'u1', 2), ('cal', 'u1', 2)])
assert DTYPE.itemsize == SAMPLE.size
HZ = 400
SHORT = (1, 2, 4, 6, 8, 10, 13, 16, 20, 25, 32, 40, 50, 64, 80, 100, 125, 160, 200)


def seconds(path, n):
    # Use full one-second blocks. Reject the entire block containing a gap,
    # including gaps at block boundaries, so no Allan pair can span a break.
    means, good = [], []
    last = cal = None
    breaks = invalid = changes = moving = 0
    total_us = 0
    with path.open('rb') as f:
        for offset in range(0, n, 120):
            rows = np.fromfile(f, DTYPE, min(120, n-offset)*HZ)
            stamps = rows['stamp']
            dt = np.diff(stamps, prepend=last if last is not None else stamps[0]-2500)
            gap = (dt < 2000) | (dt > 3000)
            breaks += int(gap.sum())
            last = stamps[-1]
            if cal is None:
                cal = rows['cal'][0].copy()
            changed = (rows['cal'] != cal).any(axis=1)
            changes += int(changed.sum())
            bad = ((rows['relative'] != 0) | rows['clip'].any(axis=1) |
                   ((rows['period'] < 2000) | (rows['period'] > 3000)).any(axis=1) |
                   ~np.isfinite(rows['imu']).all(axis=1))
            invalid += int(bad.sum())
            x = rows['imu'].reshape(-1, HZ, 6).astype(float)
            avg, sd = x.mean(axis=1), x.std(axis=1)
            # Empirical stillness checks for the X5 bench. Keep the static
            # gyro offset in the data; a constant offset cancels in Allan differences.
            motion = ((np.linalg.norm(avg[:, :3], axis=1) > .03) |
                      (abs(np.linalg.norm(avg[:, 3:], axis=1)-9.81) > .4) |
                      (sd[:, :3].max(axis=1) > .008) | (sd[:, 3:].max(axis=1) > .06))
            moving += int(motion.sum())
            valid = ~(gap | changed | bad).reshape(-1, HZ).any(axis=1) & ~motion
            total_us += int(dt.reshape(-1, HZ)[valid].sum())
            means.append(avg)
            good.append(valid)
    means, good = np.vstack(means), np.concatenate(good)
    if not good.any():
        raise ValueError('No clean stationary seconds')
    center = np.median(means[good], axis=0)
    rate = float(good.sum()*HZ*1e6/total_us)
    good &= (np.linalg.norm(means[:, 3:]-center[3:], axis=1) < .08)
    good &= (np.linalg.norm(means[:, :3]-center[:3], axis=1) < .005)
    report = dict(sample_rate_hz=rate, timing_breaks=breaks, invalid_samples=invalid,
                  different_calibration_samples=changes, motion_blocks=moving,
                  total_blocks=n, accepted_blocks=int(good.sum()), median_static_xyz=center.tolist())
    return means, good, report


def static_residuals(means, good, out):
    # These are residuals of the compensated PX4 output for this power cycle.
    # A single orientation cannot separate accelerometer bias, scale and tilt.
    rows = []
    for start in range(0, len(good), 600):
        mask = good[start:start+600]
        if not mask.any():
            continue
        avg = means[start:start+600][mask].mean(axis=0)
        rows.append([start, len(mask), mask.sum(), *avg, np.linalg.norm(avg[3:])])
    np.savetxt(out/'static_windows.csv', rows, delimiter=',', comments='',
               header='start_block,blocks,accepted,gx_rad_s,gy_rad_s,gz_rad_s,ax_m_s2,ay_m_s2,az_m_s2,accel_norm_m_s2')
    avg = means[good].mean(axis=0)
    return dict(gyro_static_mean_rad_s=avg[:3].tolist(), gyro_static_mean_deg_s=np.degrees(avg[:3]).tolist(),
                accel_static_mean_m_s2=avg[3:].tolist(), accel_norm_m_s2=float(np.linalg.norm(avg[3:])),
                accel_bias_xyz_m_s2=None, scope='Single pose, single run, diagnostics only')


def allan(path, means, good, rate):
    # Adjacent non-overlapping averages within each clean second for short tau.
    sums = np.zeros((len(SHORT), 6))
    with path.open('rb') as f:
        for start in range(0, len(good), 120):
            mask = good[start:start+120]
            raw = np.fromfile(f, DTYPE, len(mask)*HZ)['imu'].reshape(-1, HZ, 6)[mask]
            if not len(raw):
                continue
            cumulative = np.zeros((len(raw), HZ+1, 6))
            np.cumsum(raw, axis=1, dtype=float, out=cumulative[:, 1:])
            for i, m in enumerate(SHORT):
                diff = np.diff(cumulative[:, ::m], n=2, axis=1) / m
                sums[i] += np.einsum('ijk,ijk->k', diff, diff)
    rows = []
    for m, square in zip(SHORT, sums):
        count = (HZ//m - 1)*int(good.sum())
        rows.append([m/rate, count, *np.sqrt(square/(2*count))])
    # At longer tau use overlapping Allan deviation but estimate the amount
    # of independent data conservatively, counting only disjoint blocks.
    edges = np.flatnonzero(np.diff(np.r_[False, good, False])).reshape(-1, 2)
    prefix = np.vstack([np.zeros(6), np.cumsum(np.where(good[:, None], means, 0), axis=0)])
    invalid = np.r_[0, np.cumsum(~good)]
    for m in np.unique(np.geomspace(1, 3600, 85).round().astype(int)):
        blocks = np.maximum((edges[:, 1]-edges[:, 0])//m - 1, 0).sum()
        if blocks < 16:
            break
        valid = invalid[2*m:] == invalid[:-2*m]
        diff = (prefix[2*m:] - 2*prefix[m:-m] + prefix[:-2*m])[valid]/m
        rows.append([m*HZ/rate, blocks, *np.sqrt(np.mean(diff**2, axis=0)/2)])
    return np.array(rows)


def fit(curve, axis, walk):
    # Kalibr: white noise at tau=1s, bias random walk at tau=3s.
    target = .5 if walk else -.5
    lo, hi = (3, 3600) if walk else (.02, 1.1)
    t, pairs, sigma = curve[:, 0], curve[:, 1], curve[:, axis+2]
    ok = (t >= lo) & (t <= hi) & (pairs >= 30) & (sigma > 0) & np.isfinite(sigma)
    candidates = []
    for begin in t[ok]:
        select = ok & (t >= begin) & (t <= 6*begin)
        x, y = np.log(t[select]), np.log(sigma[select])
        if len(x) < 6 or x[-1]-x[0] < np.log(4):
            continue
        slope = float(np.polyfit(x, y, 1)[0])
        err = float(np.std(y-target*x))
        if abs(slope-target) > .12 or err > .09:
            continue
        coeff = np.exp(np.mean(y-target*x)) * (np.sqrt(3) if walk else 1)
        candidates.append((err+.3*abs(slope-target), dict(coefficient=float(coeff), slope=slope,
                          log_rms=err, tau_s=[float(begin), float(t[select][-1])])))
    return min(candidates, key=lambda c: c[0])[1] if candidates else None


def analyze(folder, out, preview=False):
    meta = json.loads((folder/'status.json').read_text())
    path = folder/'imu.bin'
    if meta['layout'] != SAMPLE.format or meta['topic'] != TOPIC:
        raise ValueError('Unexpected recording format or topic')
    if not preview and (meta['state'] != 'recorded' or path.stat().st_size != meta['samples']*SAMPLE.size):
        raise ValueError('Recording incomplete, use --preview for diagnostics')
    n = min(meta['samples'], path.stat().st_size//SAMPLE.size)//HZ
    if n < 30:
        raise ValueError('Need at least 30 seconds')
    means, good, report = seconds(path, n)
    if good.sum() < 30:
        raise ValueError('Insufficient stationary data')
    curve = allan(path, means, good, report['sample_rate_hz'])
    out.mkdir(parents=True, exist_ok=True)
    np.savetxt(out/'allan.csv', curve, delimiter=',', header='tau_s,block_pairs,gx,gy,gz,ax,ay,az', comments='')
    report.update(recording=meta, preview=preview, fits={}, candidates={}, missing=[],
                  static_residuals=static_residuals(means, good, out))
    for name, axis in [('gyroscope', 0), ('accelerometer', 3)]:
        for walk, suffix in [(False, 'noise_density'), (True, 'random_walk')]:
            key = name+'_'+suffix
            fits = [fit(curve, axis+j, walk) if not walk or good.sum() >= 3600 else None for j in range(3)]
            report['fits'][key] = fits
            if all(fits):
                report['candidates'][key] = float(np.sqrt(np.mean([v['coefficient']**2 for v in fits])))
            else:
                report['missing'].append(key)
    report['ready_for_replay'] = bool(not preview and not report['missing'] and good.sum() >= 15*3600
                                      and good.mean() > .95 and not meta['calibration_changes']
                                      and not report['different_calibration_samples'])
    if report['ready_for_replay']:
        config = dict(rostopic=TOPIC, update_rate=HZ, **report['candidates'])
        (out/'imu-candidate.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    (out/'quality.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--preview', action='store_true')
    args = parser.parse_args()
    analyze(args.folder, args.out, args.preview)
