# Copyright 2026 multipanda_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
"""Offline cross-language tests. No FCI connection, ROS graph or controller."""

from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np

READER = Path(__file__).resolve().parents[1] / 'scripts' / 'check_fci_trace.py'


def verify(path, expected, *options):
    """Check the installed command's exit status convention."""
    result = subprocess.run([sys.executable, str(READER), str(path), *options],
                            capture_output=True, text=True)
    if result.returncode != expected:
        raise AssertionError((path, result.returncode, result.stdout, result.stderr))
    return result.stdout


def test_trace(root, fixture):
    """Test two epochs, an injected 2 ms gap, overflow accounting and damaged files."""
    for mode in ('empty', 'normal', 'gap', 'stress'):
        folder = root / mode
        folder.mkdir()
        subprocess.run([fixture, str(folder), mode], check=True)
        if mode == 'empty':
            assert not list(folder.iterdir())
            continue
        trace, = folder.iterdir()
        out = root / (mode + '.npz')
        n = 250000 if mode == 'stress' else 2500
        saved = (trace.stat().st_size - 32) // 616
        expected = int(mode == 'gap' or saved < n * 2)
        report = verify(trace, expected, '--npz', str(out))
        with np.load(out) as data:
            assert len(data['q']) + int(data['dropped']) == n * 2
            assert (data['q'][:, 0] == data['seq'] % n).all()
            assert (data['tau_j_d'][:, 2] == -2).all()
            assert (data['u_callback'][:, 3] == 4).all()
            assert (data['epoch'] == data['seq'] // n + 1).all()
        if mode == 'normal':
            assert report.count('write_reused=1 write_skips=1 ') == 2
            verify(trace, 2, '--npz', str(out))
            damaged = folder / 'bad.bin'
            content = trace.read_bytes()
            for bad in (content[:-1], b'bad' + content[3:], content[:-24] + bytes(24)):
                damaged.write_bytes(bad)
                verify(damaged, 2)
            incomplete = trace.with_suffix('.part')
            trace.rename(incomplete)
            verify(incomplete, 2)


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as temp:
        test_trace(Path(temp), sys.argv[1])
