#!/usr/bin/env python3
# Copyright 2026 multipanda_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
"""Check FCITR001 callback timing and recording continuity, optionally export NPZ."""

import argparse
from pathlib import Path

import numpy as np


SCALARS = ('epoch seq robot_ms period_ms entry_ns write_seq write_ns mode errors '
           'contact collision finished').split()
JOINTS = 'q dq tau_j tau_j_d dtau_j theta dtheta tau_ext u_callback'.split()
FRAME = np.dtype([(k, '<u8') for k in SCALARS] +
                 [('success', '<f8'), ('mass', '<f8')] +
                 [(k, '<f8', (7,)) for k in JOINTS])


def load(path):
    """Reject unfinished files and inconsistent sequence counters."""
    if path.suffix != '.bin':
        raise ValueError('require finalized .bin')
    size = path.stat().st_size
    if size < 32 or (size - 32) % FRAME.itemsize:
        raise ValueError('size mismatch / incomplete trace')
    with path.open('rb') as stream:
        if stream.read(8) != b'FCITR001':
            raise ValueError('unknown format')
        stream.seek(-24, 2)
        produced, saved, drops = map(int, np.frombuffer(stream.read(24), '<u8'))
    if produced != saved + drops or saved != (size - 32) // FRAME.itemsize or not saved:
        raise ValueError('inconsistent counters or no callbacks')
    data = np.memmap(path, dtype=FRAME, mode='r', offset=8, shape=(saved,))
    seq, epoch = data['seq'], data['epoch']
    if (int(seq[-1]) >= produced or np.any(seq[1:] <= seq[:-1]) or
            np.any(epoch[1:] < epoch[:-1])):
        raise ValueError('invalid callback sequence')
    return data, drops


def check(data, drops):
    """Test each torque loop separately. Command reuse is diagnostic only."""
    print(f'saved={len(data)} dropped={drops}')
    ok = drops == 0
    boundaries = np.flatnonzero(np.diff(data['epoch'])) + 1
    for block in np.split(data, boundaries):
        epoch = block['epoch'][0]
        adjacent = np.diff(block['seq']) == 1
        delta = np.diff(block['robot_ms'].astype(np.int64))
        period = block['period_ms'][1:]
        writes = np.diff(block['write_seq'].astype(np.int64))
        first = int(block['period_ms'][0])
        if len(block) < 2 or first or np.any((delta != 1) | (period != 1) | ~adjacent):
            ok = False
        print(f'epoch={epoch} frames={len(block)} first_ms={first} '
              f'robot_dt_not_1={np.count_nonzero(adjacent & (delta != 1))} '
              f'period_not_1={np.count_nonzero(period != 1)} '
              f'seq_breaks={np.count_nonzero(~adjacent)} '
              f'max_robot_dt_ms={delta.max(initial=0)}')
        print(f'  write_reused={np.count_nonzero(adjacent & (writes == 0))} '
              f'write_skips={np.count_nonzero(adjacent & (writes > 1))} '
              f'no_write={np.count_nonzero(block["write_seq"] == 0)} '
              f'errors={np.count_nonzero(block["errors"])} '
              f'contact={np.count_nonzero(block["contact"])} '
              f'collision={np.count_nonzero(block["collision"])} '
              f'finished={int(block["finished"][-1])} '
              f'min_success={block["success"].min():.4f}')
    return ok


def main():
    """Return 0 for continuous timestamps, 1 for gaps and 2 for invalid input."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file', type=Path)
    parser.add_argument('--npz', type=Path, help='new file, includes all saved rows even on gaps')
    args = parser.parse_args()
    try:
        data, drops = load(args.file)
        passed = check(data, drops)
        if args.npz:
            with args.npz.open('xb') as stream:
                np.savez(stream, dropped=drops, **{k: data[k] for k in FRAME.names})
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print('callback timing and recording continuity:', 'PASS' if passed else 'FAIL')
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
