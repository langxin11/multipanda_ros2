#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10,<3.14"
# dependencies = [
#     "matplotlib==3.10.8",
#     "numpy==2.2.6",
# ]
# ///
"""Compatibility alias; use tools/analyze_circle.py for recording analysis and plots."""
from analyze_circle import main

if __name__ == '__main__':
    main()
