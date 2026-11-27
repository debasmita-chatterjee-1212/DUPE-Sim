#!/usr/bin/env python3
"""Summarise a DUPE-Sim ground-truth log (CSV from gt_logger).

  ros2 run dupe_sim_evaluation summarize_run.py ~/dupe_sim_logs/run_<time>.csv
  ros2 run dupe_sim_evaluation summarize_run.py            # newest log
"""
import glob
import os
import sys

import numpy as np


def load(path):
    data = np.genfromtxt(path, delimiter=",", names=True)
    if data.size < 2:
        sys.exit(f"{path}: fewer than 2 rows")
    return data


def newest_log():
    logs = sorted(glob.glob(os.path.expanduser("~/dupe_sim_logs/run_*.csv")), key=os.path.getmtime)
    if not logs:
        sys.exit("no logs in ~/dupe_sim_logs")
    return logs[-1]


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else newest_log()
    d = load(path)
    t = d["t"]
    step = np.hypot(np.diff(d["gt_x"]), np.diff(d["gt_y"]))
    slip = d["slip_long"][np.isfinite(d["slip_long"])]
    err = d["odom_err_xy"][np.isfinite(d["odom_err_xy"])]
    deg = np.degrees

    print(f"log:                {path}")
    print(f"rows:               {d.size}  ({d.size / max(t[-1] - t[0], 1e-9):.1f} Hz)")
    print(f"sim time:           {t[0]:.2f} -> {t[-1]:.2f} s")
    print(f"path length:        {step.sum():.2f} m")
    print(f"height range:       {d['gt_z'].min():.2f} -> {d['gt_z'].max():.2f} m")
    print(f"max |roll|:         {deg(np.abs(d['gt_roll']).max()):.1f} deg")
    print(f"max |pitch|:        {deg(np.abs(d['gt_pitch']).max()):.1f} deg")
    if slip.size:
        print(f"slip (cmd-based):   median {np.median(slip):.3f}, p95 {np.percentile(slip, 95):.3f}")
    if err.size:
        print(f"odometry drift:     final {err[-1]:.3f} m, max {err.max():.3f} m")


if __name__ == "__main__":
    main()
