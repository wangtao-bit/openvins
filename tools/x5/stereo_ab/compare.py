"""Check replay alignment and pool counts (not per-frame percentages)."""
import argparse
import csv
import math
from collections import deque
from pathlib import Path
from statistics import median

REGULARIZED = ('E1G', 'E10', 'E11', 'E12', 'E13', 'E14', 'E15', 'E18', 'E19', 'E20')
MOTION = ('E7', 'E8', 'E9', 'E10', 'E11', 'E12', 'E13', 'E14', 'E15', 'E18', 'E19', 'E20')
EARLY = ('E5', 'E6', *MOTION)


def read(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def check_startup(run, group, frames):
    path = run / 'startup.csv'
    if group != 'E9':
        if path.exists():
            raise ValueError(f'{run}: unexpected startup check')
        return
    rows = read(path)
    if len(rows) != 1 or rows[0]['update_ns'] != frames[0]['update_ns']:
        raise ValueError(f'{run}: expected one startup check on the first measured frame')
    r = rows[0]
    before, sigma, after, dp, dv, angle = (float(r[k]) for k in (
        'before_mps2', 'sigma_dir_mps2', 'after_mps2', 'proposed_dp_m', 'proposed_dv_mps', 'proposed_dtheta_rad'))
    if (r['applied'] not in ('0', '1') or r['dynamic'] not in ('0', '1') or
            not all(math.isfinite(x) and x >= 0 for x in (before, sigma, after, dp, dv, angle))):
        raise ValueError(f'{run}: invalid startup diagnostic')
    applied = int(r['applied'])
    if applied and not (int(r['dynamic']) and sigma > 0.2 and before > max(0.6, 2 * math.hypot(sigma, 0.2))
                        and after < before and dp <= 0.02 and dv <= 0.2 and angle <= 0.1):
        raise ValueError(f'{run}: unsupported startup correction')
    if not applied and after != before:
        raise ValueError(f'{run}: startup changed without an update')
    frames[0]['startup_applied'] = applied


def check_regularization(run, group, frames, first_stamp):
    path = run / 'bias.csv'
    if group not in REGULARIZED:
        if path.exists():
            raise ValueError(f'{run}: unexpected regularization report')
        return False
    rows = read(path)
    first = next((f for f in frames if int(f['inliers'])), None)
    if not rows and first is None:
        return False
    if len(rows) != 1:
        raise ValueError(f'{run}: expected one first-inlier check')
    r = rows[0]
    at_init = r['update_ns'] == first_stamp
    if not at_init and (first is None or (r['update_ns'], r['inliers']) != (first['update_ns'], first['inliers'])):
        raise ValueError(f'{run}: check was not at the first MSCKF update')
    sigma, proposed, used = (float(r[k]) for k in ('prior_sigma_dir_mps2', 'proposed_step_mps2', 'used_step_mps2'))
    if (int(r['inliers']) < 1 or r['dynamic'] not in ('0', '1') or r['applied'] not in ('0', '1') or
            not all(math.isfinite(x) and x >= 0 for x in (sigma, proposed, used))):
        raise ValueError(f'{run}: invalid bias diagnostic')
    applied = int(r['applied'])
    if applied and not (int(r['dynamic']) and int(r['inliers']) <= 2 and sigma > 0.4 and proposed > (0.4 if group in ("E15", "E18", "E19", "E20") else 0.6) and used < proposed):
        raise ValueError(f'{run}: unsupported bias regularization')
    if not applied and used != proposed:
        raise ValueError(f'{run}: changed bias step without regularization')
    frames[0]['startup_applied'] = applied
    return at_init and applied


def check_backend(run, group, frames):
    trace = read(run / 'drift.csv')
    if len(trace) != len(frames):
        raise ValueError(f'{run}: incomplete backend trace')
    last_recovery = -math.inf
    recent = deque(maxlen=3)
    for f, d in zip(frames, trace):
        at = f'{run}: {f["update_ns"]}'
        if abs(float(d['cam_s']) - int(f['update_ns']) * 1e-9) > 1e-6:
            raise ValueError(f'{at}: backend timestamp mismatch')
        if group in ('E18', 'E19', 'E20'):
            if (int(d['pose_valid']) == 0) != (int(d['pose_stamp_ns']) < 0):
                raise ValueError(f'{at}: suspended pose and output stamp disagree')
            if int(d['stationary_reset']) and (not int(d['pose_valid']) or float(d['still_s']) < .8):
                raise ValueError(f'{at}: unverified stationary restart')
        failed = int(d['triangulation_bad_condition']) + int(d['tri_bad_depth'])
        tested = int(d['reprojection_tested'])
        if (failed != int(f['tri_fail']) or not 0 <= int(d['tri_low_angle_mono']) <= int(d['tri_low_angle']) <= int(d['triangulation_bad_condition'])
                or int(f['tri_ok']) != tested + int(d['refine_bad_depth']) + int(d['refine_low_baseline'])
                or tested != int(f['inliers']) + int(d['ms_gate_rejected'])):
            raise ValueError(f'{at}: inconsistent MSCKF counts')
        guarded = int(d['slam_guard'])
        if (guarded and group not in ('E4', 'E6', *MOTION)) or (not guarded and (int(d['slam_limited']) or int(d['slam_jump_rejected']))):
            raise ValueError(f'{at}: unexpected landmark guard')
        if 'early_candidates' in d or group in EARLY:
            tried, used, temporal = (int(d[k]) for k in ('early_candidates', 'early_used', 'temporal_msckf'))
            if not (0 <= used <= tried <= 8 and 0 <= used <= temporal <= int(f['inliers']) and
                    tried <= int(f['msckf_candidates']) <= int(f['msckf_limit'])) or (tried and group not in EARLY):
                raise ValueError(f'{at}: invalid early update counts')
            f.update(early_candidates=tried, early_used=used, temporal_msckf=temporal)
        if 'early_gate_rejected' in d or group in MOTION:
            rejected = int(d['early_gate_rejected'])
            points, inliers, cells = (int(d[k]) for k in ('motion_points', 'motion_inliers', 'motion_cells'))
            sigma = float(d['recovery_sigma_mps'])
            if not (0 <= rejected <= min(tried - used, int(d['ms_gate_rejected'])) and 0 <= cells <= inliers <= points
                    and 0 <= sigma <= 0.600001) or (group not in MOTION and (sigma or points)):
                raise ValueError(f'{at}: invalid motion check or early gate counts')
            stamp = float(d['cam_s'])
            if d['route'] == '零速分支':
                last_recovery = -math.inf
            error, uncertainty, depth = (float(d[k]) for k in ('motion_disagreement_mps', 'velocity_sigma_mps', 'motion_depth_ratio'))
            support = sum(int(f[k]) for k in ('inliers', 'slam_used', 'added'))
            gate_failed = rejected >= 3 and 2 * rejected >= tried
            valid = (not int(f['blackout']) and d['route'] == '视觉分支' and cells >= 4 and inliers >= 6 and
                     10 * inliers >= 7 * points and math.isfinite(depth) and depth >= 1.25 and uncertainty >= 0 and
                     4 > error > max(0.30, 4 * uncertainty) and math.isfinite(float(d['motion_speed_mps'])) and
                     support < 6 and (gate_failed or (not tried and support < 3)))
            if recent and not 0 < stamp - recent[-1][0] <= 0.05:
                recent.clear()
            if valid:
                recent.append((stamp, support, gate_failed))
            else:
                recent.clear()
            if sigma:
                if (len(recent) < 3 or not recent[0][2] or recent[0][0] - last_recovery < 0.33 - 1e-6 or
                        sum(r[2] for r in recent) < 2 or sum(r[1] for r in recent) >= 9 or
                        abs(sigma - min(0.6, error / 2)) > 1e-6):
                    raise ValueError(f'{at}: unsupported velocity uncertainty update')
                last_recovery = stamp
                recent.clear()
            f.update(early_gate_rejected=rejected, recovery=int(sigma > 0))
        f['no_correction'] = False
        if d['route'] == '视觉分支':
            def delta(prefix, suffix):
                return math.sqrt(sum((float(d[f'end_{prefix}{axis}_{suffix}']) - float(d[f'prop_{prefix}{axis}_{suffix}'])) ** 2
                                     for axis in 'xyz'))
            dp, dv = delta('p', 'm'), delta('v', 'mps')
            if not math.isfinite(dp + dv):
                raise ValueError(f'{at}: missing propagation or invalid state')
            f['no_correction'] = dp < 1e-6 and dv < 1e-6
        def position(stage):
            return [float(d[f'{stage}_p{axis}_m']) for axis in 'xyz']
        step = 0.0
        if int(f['added']):
            before = 'slam' if int(d['slam_candidates']) else 'msckf'
            step = math.dist(position(before), position('new_landmarks'))
            if not math.isfinite(step) or (guarded and step > 0.02 + 1e-9):
                raise ValueError(f'{at}: invalid new landmark correction {step} m')
        f['new_step_m'] = step
        f['guarded'] = guarded
        f['limited'] = int(d['slam_limited'])
        f['jump_rejected'] = int(d['slam_jump_rejected'])


def checked_runs(root, groups):
    reference = None
    # Compare post-update states within each treatment as well as the common prior.
    post = {}
    need_prior = any(g in REGULARIZED for g in groups)
    for group in groups:
        run = root / group
        frames = read(run / 'frames.csv')
        matches = read(run / 'matches.csv')
        init = (run / 'init.txt').read_bytes()
        stamps = [(f['update_ns'], f['right_ns'], f['imu_count'], f.get('blackout', '0')) for f in frames]
        if not init or not stamps or not matches:
            raise ValueError(f'{run}: incomplete replay')
        if group == 'E20' and any(not 0 <= float(f['raw_weight']) <= 1 for f in frames):
            raise ValueError(f'{run}: invalid stereo raw weight')
        check_startup(run, group, frames)
        first_stamp = init.splitlines()[0].split()[1].decode()
        changed = check_regularization(run, group, frames, first_stamp)
        prior = (run / 'pre_update.txt').read_bytes() if need_prior else init
        if not prior or prior.splitlines()[0] != init.splitlines()[0]:
            raise ValueError(f'{run}: missing or misaligned pre-update snapshot')
        treatment = (changed, bool(changed and group in ('E13', 'E14', 'E15', 'E18', 'E19', 'E20')))
        if post.setdefault(treatment, init) != init:
            raise ValueError(f'{run}: inconsistent state after identical first-update treatment')
        if reference is None:
            reference = prior, stamps
        elif reference != (prior, stamps):
            raise ValueError(f'{run}: initialization or input timeline differs from {groups[0]}')
        if set(groups).intersection(('E3', 'E4', *EARLY)):
            check_backend(run, group, frames)
        for f in frames:
            if (group == 'D' or group.startswith('E')) and (int(f['over2']) or int(f['undefined']) or int(f['tracked_rejected']) < 0):
                raise ValueError(f'{run}: invalid temporal filter at {f["update_ns"]}')
            if any(g.startswith('E') for g in groups):
                attempted, recovered = int(f['attempted']), int(f['recovered'])
                if not (0 <= recovered <= attempted <= 15 and recovered <= int(f['observed'])) or (
                        not group.startswith('E') and attempted) or (int(f.get('blackout', 0)) and recovered):
                    raise ValueError(f'{run}: invalid recovery at {f["update_ns"]}')
        for m in matches:
            valid = group == 'A' or float(m['epi_px']) <= 2
            if group == 'C':
                valid = valid and float(m['fb_px']) <= 1
            if int(m['keep']) != valid:
                raise ValueError(f'{run}: inconsistent filter at {m["update_ns"]}')
        yield group, frames, matches


def stats(name, group, sequences, matches):
    frames = [f for seq in sequences for f in seq]
    def total(key):
        return sum(float(f[key]) for f in frames)

    def ratio(n, d):
        return n / d if d else math.nan

    kept = [m for m in matches if int(m['keep'])]
    epi = [float(m['epi_px']) for m in kept if math.isfinite(float(m['epi_px']))]
    reproj = [float(m['reproj_px']) for m in kept if math.isfinite(float(m['reproj_px']))]
    rejected = sum(int(f.get('tracked_rejected', 0)) for f in frames)
    recovered = sum(int(f.get('recovered', 0)) for f in frames)
    attempted = sum(int(f.get('attempted', 0)) for f in frames)
    costs = [float(f['recovery_ms']) for f in frames if int(f.get('attempted', 0))]
    longest, longest_weak, gaps, delays = 0, 0, 0, []
    for seq in sequences:
        streak, weak, delay = 0, 0, None
        for f in seq:
            weak = weak + 1 if f.get('no_correction') else 0
            longest_weak = max(longest_weak, weak)
            if f.get('route') == '视觉分支' and not any(int(f[k]) for k in ('inliers', 'slam_used', 'added')):
                streak += 1
                longest = max(longest, streak)
            else:
                streak = 0
            if int(f.get('blackout', 0)):
                delay = 0
            elif delay is not None:
                gaps += delay == 0
                delay += 1
                if int(f['observed']) >= 10:
                    delays.append(delay)
                    delay = None
    return dict(sequence=name, group=group, frames=len(frames), candidates=len(matches), kept=len(kept),
                epi_median_px=median(epi) if epi else math.nan, undefined=len(kept)-len(epi),
                over2_pct=ratio(100*sum(e > 2 for e in epi), len(epi)),
                dlt_ok_pct=ratio(100*len(reproj), len(kept)),
                dlt_reproj_median_px=median(reproj) if reproj else math.nan,
                tracked_checked=int(total('observed'))-recovered+rejected, tracked_rejected=rejected,
                tracked=int(total('observed')), tracked_over2_pct=ratio(100*total('over2'), total('observed')-total('undefined')),
                msckf_tri_pct=ratio(100*total('tri_ok'), total('tri_ok')+total('tri_fail')),
                msckf_rms_px=math.sqrt(ratio(total('sse'), total('obs'))), msckf_inliers=int(total('inliers')),
                pairs_mean=total('observed')/len(frames), zero_pairs=sum(int(f['observed']) == 0 for f in frames),
                zero_visible=sum(not int(f.get('blackout', 0)) and not int(f['observed']) for f in frames),
                attempted=attempted, recovered=recovered, active_mean_ms=ratio(sum(costs), len(costs)),
                max_new_step_m=max((f['new_step_m'] for f in frames if 'new_step_m' in f), default=''),
                guarded_frames=int(total('guarded')) if 'guarded' in frames[0] else '',
                limited=int(total('limited')) if 'limited' in frames[0] else '',
                jump_rejected=int(total('jump_rejected')) if 'jump_rejected' in frames[0] else '',
                longest_no_update=longest if all('route' in f for f in frames) else '',
                longest_no_correction=longest_weak if 'no_correction' in frames[0] else '',
                early_candidates=int(total('early_candidates')) if 'early_candidates' in frames[0] else '',
                early_used=int(total('early_used')) if 'early_used' in frames[0] else '',
                early_gate_rejected=int(total('early_gate_rejected')) if 'early_gate_rejected' in frames[0] else '',
                motion_recoveries=int(total('recovery')) if 'recovery' in frames[0] else '',
                raw_blend_frames=sum(float(f.get('raw_weight', 0)) > 0 for f in frames),
                startup_applied=sum(seq[0].get('startup_applied', 0) for seq in sequences),
                temporal_msckf=int(total('temporal_msckf')) if 'temporal_msckf' in frames[0] else '',
                blackouts=gaps, reached10=len(delays), median_frames10=median(delays) if delays else '',
                worst_frames10=max(delays, default=''))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+', help='Directories with matching sets of replay groups')
    parser.add_argument('-o', '--output', type=Path, required=True)
    args = parser.parse_args()
    rows = []
    groups = [g for g in ('A', 'B', 'C', 'D', 'E1', 'E1G', 'E2', 'E3', 'E4', *EARLY) if any((r / g).is_dir() for r in args.runs)]
    if len(groups) < 2 or (set(groups) & set('ABC') and not set('ABC').issubset(groups)):
        parser.error('Expected at least two groups; A/B/C must be compared together')
    pooled = {key: ([], []) for key in groups}
    for root in args.runs:
        for group, frames, matches in checked_runs(root, groups):
            rows.append(stats(root.name, group, [frames], matches))
            pooled[group][0].append(frames)
            pooled[group][1].extend(matches)
    if len(args.runs) > 1:
        rows.extend(stats('all', group, *data) for group, data in pooled.items())
    with args.output.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    main()
