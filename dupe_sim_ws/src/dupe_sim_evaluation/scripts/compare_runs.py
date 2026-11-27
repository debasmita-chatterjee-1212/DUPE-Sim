#!/usr/bin/env python3
"""Repeatability check: compare the true trajectories of several runs of one scenario.

Each run is resampled on a common sim-time grid; the report gives the largest and final
position difference of every run against the first.

  ros2 run dupe_sim_evaluation compare_runs.py run_a.csv run_b.csv run_c.csv
  ros2 run dupe_sim_evaluation compare_runs.py --last 3       # newest three logs
"""
import glob
import os
import sys

import numpy as np


def load(path):
    d = np.genfromtxt(path, delimiter=",", names=True)
    t = d["t"] - d["t"][0]
    return t, d["gt_x"], d["gt_y"], d["gt_z"]


def main():
    args = sys.argv[1:]
    if len(args) == 2 and args[0] == "--last":
        logs = sorted(glob.glob(os.path.expanduser("~/dupe_sim_logs/run_*.csv")),
                      key=os.path.getmtime)
        args = logs[-int(args[1]):]
    if len(args) < 2:
        sys.exit(__doc__)

    runs = [load(p) for p in args]
    end = min(r[0][-1] for r in runs)
    grid = np.arange(0.0, end, 0.02)
    res = [np.stack([np.interp(grid, r[0], r[k]) for k in (1, 2, 3)], axis=1) for r in runs]

    print(f"reference: {args[0]}  ({end:.1f} s compared)")
    worst = 0.0
    for path, xyz in zip(args[1:], res[1:]):
        dist = np.linalg.norm(xyz - res[0], axis=1)
        worst = max(worst, dist.max())
        print(f"  {os.path.basename(path)}: max diff {dist.max() * 100:.1f} cm, "
              f"final diff {dist[-1] * 100:.1f} cm")
    print(f"worst max difference: {worst * 100:.1f} cm")


if __name__ == "__main__":
    main()
