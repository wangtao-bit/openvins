#!/usr/bin/env python3
"""Verify deterministic E26 outputs from two builds on the same input and host."""
import argparse
from hashlib import sha256
from pathlib import Path

# Frame timings, CPU IDs and wall-clock costs are intentionally excluded.
OUTPUTS = ('init.txt', 'pre_update.txt', 'drift.csv', 'local.tum', 'travel.tum')


def digest(path):
    fingerprint = sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            fingerprint.update(block)
    return fingerprint.digest()


def compare(expected, actual):
    for name in OUTPUTS:
        before, after = expected / name, actual / name
        if not before.stat().st_size or digest(before) != digest(after):
            raise ValueError(f'{name} is empty or differs between {expected} and {actual}')
    with (actual / 'travel.tum').open() as stream:
        return sum(1 for line in stream if line.strip())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline', type=Path)
    parser.add_argument('candidate', type=Path)
    args = parser.parse_args()
    try:
        count = compare(args.baseline, args.candidate)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f'{args.candidate.name}: {count} poses, {len(OUTPUTS)} files matched')


if __name__ == '__main__':
    main()
