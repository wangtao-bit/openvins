"""Check replay alignment and pool counts (not per-frame percentages)."""
import argparse
import csv
import math
from collections import deque
from pathlib import Path
from statistics import median

REGULARIZED = ('E1G', 'E10', 'E11', 'E12', 'E13', 'E14', 'E15', 'E18', 'E19', 'E20', 'E21', 'E22', 'E23', 'E24', 'E25', 'E26')
MOTION = ('E7', 'E8', 'E9', 'E10', 'E11', 'E12', 'E13', 'E14', 'E15', 'E18', 'E19', 'E20', 'E21', 'E22', 'E23', 'E24', 'E25', 'E26')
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
    if applied and not (int(r['dynamic']) and int(r['inliers']) <= 2 and sigma > 0.4 and proposed > (0.4 if group in ("E15", "E18", "E19", "E20", "E21", "E22", "E23", "E24", "E25", "E26") else 0.6) and used < proposed):
        raise ValueError(f'{run}: unsupported bias regularization')
    if not applied and used != proposed:
        raise ValueError(f'{run}: changed bias step without regularization')
    frames[0]['startup_applied'] = applied
    return at_init and applied


def check_local(run, frames, trace):
    poses = iter(read(run / 'local.csv'))
    previous = None
    for f, d in zip(frames, trace):
        f['local_used'] = 0
        if not int(d['pose_valid']):
            previous = None
            continue
        local = next(poses, None)
        if not local or any(local[k] != d[k] for k in ('frame', 'pose_stamp_ns', 'cam_s')):
            raise ValueError(f'{run}: missing or stale local position at frame {d["frame"]}')
        if any(local['q'+k] != d['end_q'+k] for k in 'xyzw'):
            raise ValueError(f'{run}: local attitude differs from EKF')
        pos = tuple(float(local[k]) for k in 'xyz')
        raw = tuple(float(d['end_p'+k+'_m']) for k in 'xyz')
        used, age, ms = int(local['used']), float(local['age']), float(local['ms'])
        if (used not in (0, 1) or not all(map(math.isfinite, (*pos, *raw, age, ms))) or ms < 0 or age < 0):
            raise ValueError(f'{run}: invalid local output')
        stamp = float(local['cam_s'])
        if used:
            if not (0 < age <= .5 and int(local['n']) >= 16 and not int(f['blackout'])):
                raise ValueError(f'{run}: invalid local match')
            if previous and (not 0 < stamp - previous[0] <= .075 or
                             math.dist(previous[1], pos) > 1.5 * (stamp - previous[0]) + .015 + 1e-7):
                raise ValueError(f'{run}: unsupported local step')
        elif previous and not int(d['stationary_reset']):
            expected = tuple(p + r - old for p, r, old in zip(previous[1], raw, previous[2]))
            if math.dist(expected, pos) > 1e-7:
                raise ValueError(f'{run}: offset changed without a stereo match')
        previous = stamp, pos, raw
        f['local_used'] = used
        f['local_z'] = local['z']
    if next(poses, None) is not None:
        raise ValueError(f'{run}: extra local positions')


def check_travel(run, frames, trace, robust=False, turn=False, adaptive=False):
    """Check the camera-rate output separately from the filter and the brake channel."""
    stream = iter(read(run / 'travel.csv'))
    last_stereo = -math.inf
    previous_bias = None
    last_anchor = -math.inf
    for f, d in zip(frames, trace):
        if not int(d['pose_valid']) or int(d['stationary_reset']):
            last_stereo = -math.inf
            previous_bias = None
            last_anchor = -math.inf
        if not int(d['pose_valid']):
            continue
        r = next(stream, None)
        if not r or any(r[k] != d[k] for k in ('frame', 'pose_stamp_ns', 'cam_s')):
            raise ValueError(f'{run}: missing or mistimed travel output')
        source, n = int(r['source']), int(r['inliers'])
        angle, stamp = float(r['yaw_rad']), float(r['cam_s'])
        turn_yaw, dz = 0., 0.
        if turn:
            quota, count, confirmed = (int(r[k]) for k in ('turn_quota','turn_inliers','turn_confirmed'))
            turn_yaw = float(r['turn_yaw'])
            shift = tuple(float(r['shift_'+k]) for k in 'xyz')
            dz = shift[2]
            if not (quota >= 0 and (count == 0 or 16 <= count <= 400) and confirmed in (0,1)
                    and all(map(math.isfinite, shift)) and abs(turn_yaw) <= .055
                    and (not count or not int(f['blackout']))
                    and (not confirmed or (count and 0 < stamp - last_anchor < .28))):
                raise ValueError(f'{run}: invalid turn recovery evidence at {stamp}')
            if count:
                last_anchor = stamp
            f['turn_quota'], f['turn_confirmed'] = quota, confirmed
        if not (source in range(4 if robust else 3) and (n >= 12 if source == 1 else n == 0)
                and all(math.isfinite(float(r[k])) for k in ('x', 'y', 'z', 'ms', 'yaw_rad'))
                and float(r['ms']) >= 0 and abs(angle - turn_yaw) <= .260000001
                and abs(float(r['z']) - float(f['local_z']) - dz) < 1e-8
                and (not source or not f['local_used']) and (source != 1 or not int(f['blackout']))):
            raise ValueError(f'{run}: invalid travel state or evidence at {stamp}')
        if robust:
            tracks, count, cells = (int(r[k]) for k in ('flow_tracks', 'flow_inliers', 'flow_cells'))
            bias = tuple(float(r['bg'+k]) for k in 'xyz')
            learning = int(r['updating_bias'])
            speed = math.hypot(*(float(d['end_v'+k+'_mps']) for k in 'xyz'))
            correction = float(r['transverse_mps'])
            if not (0 <= cells <= min(12, count) and count <= tracks <= 240 and 0 <= correction <= 4.00000001
                    and math.hypot(*bias) <= .006000001 and learning in (0, 1)
                    and (speed < .25 if learning else previous_bias is None or previous_bias == bias)
                    and (count >= 12 and cells >= 4 and speed >= 8 if source == 3 else correction == 0)):
                raise ValueError(f'{run}: inconsistent bearing or gyro bias at {stamp}')
            previous_bias = bias
        if adaptive:
            prior = float(r['propagated_speed_mps'])
            correction = float(r['speed_adjustment_mps'])
            evidence = int(r['recovery_kind'])
            if not (math.isfinite(prior) and (prior >= 0 or prior == -1)
                    and abs(correction) <= 1.5 and (not correction or (prior >= 0 and speed >= 12))
                    and evidence in (0, 1, 2)
                    and (not evidence or (int(d['temporal_msckf']) == 0 and int(d['slam_used']) == 0
                                          and not int(f['blackout']) and float(d['unsupported_s']) == 0))):
                raise ValueError(f'{run}: unsupported velocity correction at {stamp}')
            f['speed_adjustment'] = correction
            f['recovery_kind'] = evidence
        if source == 1:
            last_stereo = stamp
        if source == 2 and not 0 < stamp - last_stereo < .5:
            raise ValueError(f'{run}: stale stereo correction at {stamp}')
        x, y, z, w = [float(d['end_q'+k]) for k in 'xyzw']
        c, s = math.cos(angle*.5), math.sin(angle*.5)
        rotated = (c*x-s*y, s*x+c*y, c*z+s*w, c*w-s*z)
        if not math.dist(rotated, [float(r['q'+k]) for k in 'xyzw']) < 1e-7:
            raise ValueError(f'{run}: inconsistent travel orientation at {stamp}')
        f['travel_source'] = source
    if next(stream, None) is not None:
        raise ValueError(f'{run}: extra travel poses')


def check_backend(run, group, frames):
    trace = read(run / 'drift.csv')
    if len(trace) != len(frames):
        raise ValueError(f'{run}: incomplete backend trace')
    if group in ('E22', 'E23', 'E24', 'E25', 'E26'):
        check_local(run, frames, trace)
    if group in ('E23', 'E24', 'E25', 'E26'):
        check_travel(run, frames, trace, group in ('E24', 'E25', 'E26'), group in ('E25', 'E26'), group == 'E26')
    last_recovery = -math.inf
    recent = deque(maxlen=3)
    slow = deque(maxlen=5)
    for f, d in zip(frames, trace):
        at = f'{run}: {f["update_ns"]}'
        if abs(float(d['cam_s']) - int(f['update_ns']) * 1e-9) > 1e-6:
            raise ValueError(f'{at}: backend timestamp mismatch')
        if group in ('E18', 'E19', 'E20', 'E21', 'E22', 'E23', 'E24', 'E25', 'E26'):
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
            slow_sigma = 0
            if group in ('E21', 'E22', 'E23', 'E24', 'E25', 'E26'):
                slow_sigma = float(f['slow_sigma_mps'])
                speed = float(f['slow_speed_mps'])
                disagreement = float(f['slow_difference_mps'])
                count = int(f['slow_frames'])
                if slow and not 0 < stamp - slow[-1] <= .05:
                    slow.clear()
                if count:
                    if not (1 <= count <= 5 and not int(f['blackout']) and support <= 1 and tried >= 6 and
                            1 <= rejected <= 2 and 0 <= speed < .20 and uncertainty >= 0 and
                            max(.60, 4 * uncertainty) < disagreement < 4 and d['route'] == '视觉分支'):
                        raise ValueError(f'{at}: invalid low-speed recovery evidence')
                    if count == 1:
                        slow.clear()
                    slow.append(stamp)
                    if count != len(slow):
                        raise ValueError(f'{at}: nonconsecutive low-speed evidence')
                else:
                    slow.clear()
                if slow_sigma:
                    if (count != 5 or sigma or support or slow[0] - last_recovery < .33 - 1e-6 or
                            not math.isfinite(slow_sigma) or abs(slow_sigma - min(.6, disagreement / 2)) > 1e-6):
                        raise ValueError(f'{at}: unsupported low-speed recovery')
                    last_recovery = stamp
                    recent.clear()
                    slow.clear()
            f.update(early_gate_rejected=rejected, recovery=int(sigma > 0 or slow_sigma > 0))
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
        if group in ('E20', 'E21', 'E22', 'E23', 'E24', 'E25', 'E26') and any(not 0 <= float(f['raw_weight']) <= 1 for f in frames):
            raise ValueError(f'{run}: invalid stereo raw weight')
        check_startup(run, group, frames)
        first_stamp = init.splitlines()[0].split()[1].decode()
        changed = check_regularization(run, group, frames, first_stamp)
        prior = (run / 'pre_update.txt').read_bytes() if need_prior else init
        if not prior or prior.splitlines()[0] != init.splitlines()[0]:
            raise ValueError(f'{run}: missing or misaligned pre-update snapshot')
        treatment = (changed, bool(changed and group in ('E13', 'E14', 'E15', 'E18', 'E19', 'E20', 'E21', 'E22', 'E23', 'E24', 'E25', 'E26')))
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
                adaptive_still=sum(f.get('recovery_kind') == 1 for f in frames),
                adaptive_velocity=sum(f.get('recovery_kind') == 2 for f in frames),
                speed_corrected=sum(f.get('speed_adjustment', 0.) != 0. for f in frames),
                turn_boost=sum(f.get('turn_quota', 0) > 0 for f in frames),
                turn_confirmed=sum(f.get('turn_confirmed', 0) for f in frames),
                travel_stereo=sum(f.get('travel_source') == 1 for f in frames),
                travel_bearing=sum(f.get('travel_source') == 3 for f in frames),
                travel_bridge=sum(f.get('travel_source') == 2 for f in frames),
                local_matches=sum(f.get('local_used', 0) for f in frames),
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
