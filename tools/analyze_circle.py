#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10,<3.14"
# dependencies = [
#     "matplotlib==3.10.8",
#     "numpy==2.2.6",
# ]
# ///
"""Analyze recorded circle experiments with the shared maniplot pipeline."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'packages' / 'franka_learning_demos'))
from franka_learning_demos.report import main

if __name__ == '__main__':
    main()
