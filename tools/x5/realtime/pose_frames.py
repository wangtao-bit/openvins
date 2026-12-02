"""Recover exposure timestamps from the exact header written by the estimator."""
import csv


def exposure_stamps(run, poses, legacy_offset_ns):
    headers = [int(row['stamp_ns']) for row in poses]
    path = run / 'frames.csv'
    if path.exists():
        with path.open() as stream:
            frames = csv.DictReader(stream)
            if 'pose_stamp_ns' in (frames.fieldnames or ()):
                published = {}
                for row in frames:
                    stamp = int(row['pose_stamp_ns'])
                    if row['event'] != 'frame' or stamp < 0:
                        continue
                    if stamp in published:
                        raise ValueError(f'duplicate published pose stamp {stamp}')
                    published[stamp] = round(float(row['timestamp']) * 1e9)
                # For the asynchronous writer the frame row is admission to the outbound
                # FIFO. Verify both real DDS calls and the independent subscriber.
                calls = run / 'frames.csv.publish.csv'
                if calls.exists():
                    with calls.open() as sent:
                        actual = [int(r['pose_stamp_ns']) for r in csv.DictReader(sent)]
                    if actual != list(published):
                        raise ValueError('DDS pose writes differ from estimator FIFO sequence')
                if list(published) != headers:
                    raise ValueError('observed pose headers differ from published FIFO sequence')
                return list(published.values())
    if legacy_offset_ns is None:
        raise ValueError('online time calibration requires a frame profile with pose_stamp_ns')
    return [stamp - legacy_offset_ns for stamp in headers]
