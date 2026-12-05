#!/usr/bin/env python3
"""Summarise what the LiDAR weather model did in a run, in time windows.

  ros2 run dupe_sim_evaluation lidar_weather_summary.py              # newest lidar_<ts>.csv
  ros2 run dupe_sim_evaluation lidar_weather_summary.py ~/dupe_sim_logs/lidar_<ts>.csv --window 5

Columns (per window, % of the returns Gazebo produced):
  rain      rain intensity at the robot (0..1)
  wet       mean wetness of the terrain hit by the beams
  lost rain returns lost to attenuation in the rain
  lost wet  terrain returns mirrored away by wet ground at shallow angles
  clutter   false raindrop echoes near the sensor
  kept      returns the robot received
"""
import argparse
import csv
import glob
import os

import numpy as np


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("log", nargs="?")
    p.add_argument("--window", type=float, default=5.0)
    a = p.parse_args()
    log = a.log
    if not log:
        logs = sorted(glob.glob(os.path.expanduser("~/dupe_sim_logs/lidar_*.csv")))
        if not logs:
            raise SystemExit("no ~/dupe_sim_logs/lidar_*.csv: was lidar_weather on in that run?")
        log = logs[-1]
    rows = []
    with open(log) as f:
        for r in csv.DictReader(f):
            try:
                rows.append([float(r[k]) for k in ("t", "rain", "returns_in", "lost_rain",
                                                   "lost_wet_ground", "clutter", "returns_out",
                                                   "mean_wetness_hits")])
            except (TypeError, ValueError, KeyError):
                continue   # incomplete last line
    if not rows:
        raise SystemExit(f"{log}: no rows")
    d = np.array(rows)
    print(f"lidar log: {log}   clouds: {len(d)}")
    print("  window     rain   wet | lost rain  lost wet  clutter |  kept")
    t0 = np.floor(d[0, 0] / a.window) * a.window
    while t0 <= d[-1, 0]:
        m = (d[:, 0] >= t0) & (d[:, 0] < t0 + a.window)
        if m.any():
            w = d[m]
            n_in = w[:, 2].sum()
            pct = lambda col: 100.0 * w[:, col].sum() / max(n_in, 1)  # noqa: E731
            print(f"  {t0:4.0f}-{t0 + a.window:<4.0f}  {w[:, 1].mean():5.2f}  {w[:, 7].mean():4.2f} |"
                  f"  {pct(3):7.1f}%  {pct(4):7.1f}%  {pct(5):6.1f}% | {pct(6):5.1f}%")
        t0 += a.window


if __name__ == "__main__":
    main()
