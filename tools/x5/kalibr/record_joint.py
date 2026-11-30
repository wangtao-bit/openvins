"""Board-only joint recording. Keep the two camera streams private, not the PX4 agent."""
import argparse
import csv
import multiprocessing
import os
from pathlib import Path
import shutil
import tempfile
import time

from record import capture
from record_stereo import capture_pairs


def imu(folder, start, duration):
    os.environ['ROS_LOCALHOST_ONLY'] = '0'  # Match the running DDS agent.
    capture('imu0', folder, start, duration)


def check(folder, seconds):
    left, right = (sorted(int(p.stem) for p in (folder / side).glob('*.bmp')) for side in ('cam0', 'cam1'))
    with (folder / 'imu0.csv').open() as stream:
        rows = csv.reader(stream)
        next(rows)
        stamps = [int(row[0]) for row in rows]
    if len(stamps) < 2 or len(left) < 2 or len(left) != len(right):
        raise ValueError('Incomplete streams')
    skew = max(abs(a-b) for a,b in zip(left,right))
    gap = max(b-a for seq in (left,right) for a,b in zip(seq,seq[1:]))
    overlap = (min(left[-1],right[-1],stamps[-1])-max(left[0],right[0],stamps[0]))/1e9
    print(f'Joint: {len(left)/seconds:.1f} pairs/s, IMU {len(stamps)/seconds:.1f} Hz, '
          f'max L/R skew {skew/1e6:.3f} ms, max camera gap {gap/1e6:.1f} ms, overlap {overlap:.2f} s', flush=True)
    if (skew > 1_000_000 or overlap < 0.9*seconds or len(left)<10*seconds or
        not 380*seconds <= len(stamps) <= 420*seconds or gap > 250_000_000):
        raise ValueError('Joint timing gate failed; keep files for inspection')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('seconds',type=int)
    a = parser.parse_args()
    # One 1280x640 grayscale BMP per camera per selected trigger.
    expected = (12*a.seconds + 3)*2*821_000
    mem_available = int(next(line.split()[1] for line in Path('/proc/meminfo').read_text().splitlines()
                             if line.startswith('MemAvailable:'))) * 1024
    if (a.seconds < 1 or shutil.disk_usage(a.folder.parent).free < expected + 256*1024**2
            or shutil.disk_usage('/dev/shm').free < expected + 96*1024**2
            or mem_available < expected + 360*1024**2):
        parser.error('Not enough RAM, shared memory or disk for this duration. Use a shorter session.')
    a.folder.mkdir()
    staging = Path(tempfile.mkdtemp(prefix='kalibr-joint-', dir='/dev/shm'))
    print(f'RAM staging: {staging}; keep power on until copy finishes', flush=True)
    start = time.monotonic()+12
    worker = multiprocessing.get_context('spawn').Process(target=imu,args=(staging,start,a.seconds))
    worker.start()
    try:
        print(f'Recording starts in 12 seconds, duration {a.seconds}s', flush=True)
        capture_pairs(staging,start,a.seconds,joint=True)
        worker.join()
        if worker.exitcode != 0:
            raise RuntimeError('IMU recording failed')
        check(staging,a.seconds)
    finally:
        if worker.is_alive():
            worker.terminate()
        worker.join()
        print(f'Saving from RAM to {a.folder} (including incomplete samples if capture failed)', flush=True)
        for item in sorted(staging.iterdir()):
            shutil.move(str(item), str(a.folder / item.name))
        staging.rmdir()
