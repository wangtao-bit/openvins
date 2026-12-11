"""ROS-independent return-to-fixture statistics. SI units; quaternions are xyzw."""
import math
import statistics
from dataclasses import dataclass


def norm(values):
    return math.sqrt(sum(v * v for v in values))


def difference(a, b):
    return [x - y for x, y in zip(a, b)]


def rms(values):
    values = list(values)
    return math.sqrt(statistics.fmean(v * v for v in values)) if values else None


def percentile(values, fraction):
    values = sorted(values)
    if not values:
        return None
    index = (len(values) - 1) * fraction
    lo = int(index)
    hi = min(lo + 1, len(values) - 1)
    return values[lo] + (values[hi] - values[lo]) * (index - lo)


def unit_quaternion(q):
    if len(q) != 4 or not all(math.isfinite(v) for v in q):
        raise ValueError('quaternion must contain four finite components')
    length = norm(q)
    if length < 1e-12:
        raise ValueError('zero quaternion')
    return tuple(v / length for v in q)


def quaternion_mean(quaternions):
    """Sign-aligned normalized component mean, suitable for near-static windows."""
    anchor = quaternions[0]
    accum = [0.0] * 4
    for q in quaternions:
        sign = 1 if sum(a * b for a, b in zip(anchor, q)) >= 0 else -1
        for j in range(4):
            accum[j] += sign * q[j]
    return unit_quaternion(accum)


def angle_deg(a, b):
    # Relative unit quaternion vector/scalar gives stable angles near zero and pi.
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    xyz = (aw * bx - ax * bw - ay * bz + az * by,
           aw * by + ax * bz - ay * bw - az * bx,
           aw * bz - ax * by + ay * bx - az * bw)
    w = aw * bw + ax * bx + ay * by + az * bz
    return math.degrees(2 * math.atan2(norm(xyz), abs(w)))


@dataclass(frozen=True)
class Sample:
    stamp_ns: int
    frame_id: str
    child_frame_id: str
    position: tuple
    quaternion: tuple

    def __post_init__(self):
        if not isinstance(self.stamp_ns, int) or self.stamp_ns < 0:
            raise ValueError('timestamp must be a nonnegative integer in nanoseconds')
        if not self.frame_id or not self.child_frame_id:
            raise ValueError('frame_id and child_frame_id must not be empty')
        if len(self.position) != 3 or not all(math.isfinite(v) for v in self.position):
            raise ValueError('position must contain three finite components')
        object.__setattr__(self, 'quaternion', unit_quaternion(self.quaternion))


def window_statistics(samples):
    if len(samples) < 2:
        raise ValueError('at least two samples are required')
    # Subtract integer nanoseconds before converting, preserving subsecond resolution.
    times = [(s.stamp_ns - samples[0].stamp_ns) * 1e-9 for s in samples]
    duration = times[-1]
    if duration <= 0:
        raise ValueError('window timestamps must increase')
    position = [statistics.fmean(s.position[j] for s in samples) for j in range(3)]
    quaternion = quaternion_mean([s.quaternion for s in samples])
    radial = [norm(difference(s.position, position)) for s in samples]
    tmean = statistics.fmean(times)
    denominator = sum((t - tmean) ** 2 for t in times)
    slope = [sum((t - tmean) * (s.position[j] - position[j])
                 for t, s in zip(times, samples)) / denominator for j in range(3)]
    gaps = [(b.stamp_ns - a.stamp_ns) * 1e-9 for a, b in zip(samples, samples[1:])]
    return {
        'start_ns': samples[0].stamp_ns, 'end_ns': samples[-1].stamp_ns,
        'count': len(samples), 'duration_s': duration, 'max_gap_s': max(gaps),
        'position_m': position, 'quaternion_xyzw': list(quaternion),
        'position_rms_m': rms(radial), 'position_max_m': max(radial),
        'orientation_rms_deg': rms(angle_deg(s.quaternion, quaternion) for s in samples),
        'drift_vector_mps': slope, 'drift_speed_mps': norm(slope),
        'first_to_last_m': norm(difference(samples[-1].position, samples[0].position)),
    }


class Session:
    """One uninterrupted coordinate epoch; explicit human-triggered windows only."""
    def __init__(self, duration_s=3.0, min_samples=20, max_gap_s=0.25):
        if not math.isfinite(duration_s) or duration_s <= 0:
            raise ValueError('duration must be positive and finite')
        if min_samples < 2:
            raise ValueError('min_samples must be at least 2')
        if not math.isfinite(max_gap_s) or max_gap_s <= 0:
            raise ValueError('max_gap must be positive and finite')
        self.duration_ns = round(duration_s * 1e9)
        if self.duration_ns < 1:
            raise ValueError('duration must be at least one nanosecond')
        self.min_samples = min_samples
        self.max_gap_s = max_gap_s
        self.last = None
        self.frames = None
        self.active = None
        self.windows = []
        self.fault = None
        self.received = 0
        self.duplicates = 0
        self._next_id = 1

    @property
    def baseline(self):
        return next((w for w in self.windows
                     if w['kind'] == 'baseline' and w['status'] == 'complete'), None)

    def arm(self, kind, label=''):
        if self.fault:
            raise ValueError('session has a stream fault; start a new output directory')
        if self.active:
            raise ValueError('a window is active; cancel it first')
        if kind not in ('baseline', 'return'):
            raise ValueError('unknown window kind')
        if kind == 'baseline' and self.baseline:
            raise ValueError('baseline already exists; start a new session to replace it')
        if kind == 'return' and not self.baseline:
            raise ValueError('capture the baseline first (b)')
        self.active = {'id': self._next_id, 'kind': kind, 'label': label, 'samples': []}
        self._next_id += 1
        return self.active['id']

    def finish(self, status, reason=''):
        if not self.active:
            return None
        window = self.active
        samples = window['samples']
        record = {k: window[k] for k in ('id', 'kind', 'label')}
        record.update(status=status, reason=reason, count=len(samples))
        if samples:
            record.update(start_ns=samples[0].stamp_ns, end_ns=samples[-1].stamp_ns)
        if len(samples) >= 2:
            record.update(window_statistics(samples))
        self.windows.append(record)
        self.active = None
        return record

    def fail(self, reason):
        self.fault = reason
        return self.finish('rejected', reason)

    def feed(self, sample):
        """Return (was_accepted, associated_window_id, newly_finished_window)."""
        self.received += 1
        if self.fault:
            return False, None, None
        frames = (sample.frame_id, sample.child_frame_id)
        if self.frames is not None and frames != self.frames:
            result = self.fail(f'coordinate frames changed: {self.frames!r} -> {frames!r}')
            return False, None, result
        if self.last and sample.stamp_ns < self.last.stamp_ns:
            result = self.fail('message timestamp moved backwards (reset, replay loop or reordering)')
            return False, None, result
        if self.last and sample.stamp_ns == self.last.stamp_ns:
            self.duplicates += 1
            return False, None, None
        self.frames = frames
        self.last = sample
        if not self.active:
            return True, None, None
        window_id = self.active['id']
        samples = self.active['samples']
        if samples and (sample.stamp_ns - samples[-1].stamp_ns) * 1e-9 > self.max_gap_s:
            result = self.finish('rejected', 'message timestamp gap exceeded max_gap_s')
            return True, None, result
        samples.append(sample)
        result = None
        if sample.stamp_ns - samples[0].stamp_ns >= self.duration_ns:
            status = 'complete' if len(samples) >= self.min_samples else 'rejected'
            result = self.finish(status, '' if status == 'complete' else 'too few samples')
        return True, window_id, result


def summarize(windows):
    baseline = next((w for w in windows if w['kind'] == 'baseline'
                     and w['status'] == 'complete'), None)
    returns = [w for w in windows if w['kind'] == 'return' and w['status'] == 'complete']
    result = {'baseline': baseline, 'returns': [], 'return_count': len(returns),
              'rejected_or_cancelled_count': sum(w['status'] != 'complete' for w in windows),
              'metrics': None}
    if baseline is None or not returns:
        return result
    for w in returns:
        delta = difference(w['position_m'], baseline['position_m'])
        result['returns'].append({
            **w, 'delta_m': delta, 'horizontal_error_m': norm(delta[:2]),
            'distance_to_baseline_m': norm(delta),
            'angle_to_baseline_deg': angle_deg(w['quaternion_xyzw'], baseline['quaternion_xyzw']),
        })
    centroid = [statistics.fmean(w['position_m'][j] for w in returns) for j in range(3)]
    errors = [w['distance_to_baseline_m'] for w in result['returns']]
    angles = [w['angle_to_baseline_deg'] for w in result['returns']]
    spread = [norm(difference(w['position_m'], centroid)) for w in returns]
    result['metrics'] = {
        'baseline_distance_rms_m': rms(errors), 'baseline_distance_max_m': max(errors),
        'baseline_distance_p95_m': percentile(errors, 0.95),
        'baseline_angle_rms_deg': rms(angles), 'baseline_angle_max_deg': max(angles),
        'return_centroid_m': centroid,
        'return_bias_from_baseline_m': difference(centroid, baseline['position_m']),
        # At least two independently triggered returns are needed to report repeatability.
        'repeatability_radial_rms_m': rms(spread) if len(returns) >= 2 else None,
        'return_axis_sample_std_m': [statistics.stdev(w['position_m'][j] for w in returns)
                                     for j in range(3)] if len(returns) >= 2 else None,
    }
    return result
