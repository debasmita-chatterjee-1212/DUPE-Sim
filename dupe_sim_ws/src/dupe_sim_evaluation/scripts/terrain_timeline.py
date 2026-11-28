#!/usr/bin/env python3
"""Timeline of one run: what the terrain was doing and how the robot responded.

Joins the robot log (run_<ts>.csv, from gt_logger) with the terrain log
(terrain_<ts>.csv, from the terrain-dynamics plugin) in fixed time windows.

  ros2 run dupe_sim_evaluation terrain_timeline.py                  # newest run
  ros2 run dupe_sim_evaluation terrain_timeline.py ~/dupe_sim_logs/run_<ts>.csv --window 5
"""
import argparse
import csv
import glob
import os
from collections import Counter

import numpy as np


def newest_run():
    runs = sorted(glob.glob(os.path.expanduser("~/dupe_sim_logs/run_*.csv")),
                  key=os.path.getmtime)
    if not runs:
        raise SystemExit("no logs in ~/dupe_sim_logs")
    return runs[-1]


def load_terrain(path):
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            try:
                rows.append((float(r["t"]), r["class"], float(r["wetness"]),
                             float(r["slip_lon"])))
            except (TypeError, ValueError):
                continue  # incomplete last line (Gazebo can crash on exit before flushing)
    return rows


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("run", nargs="?", default=None)
    p.add_argument("--window", type=float, default=5.0)
    a = p.parse_args()

    run = a.run or newest_run()
    terrain_path = os.path.join(os.path.dirname(run),
                                "terrain_" + os.path.basename(run).replace("run_", "", 1))
    d = np.genfromtxt(run, delimiter=",", names=True)
    terrain = load_terrain(terrain_path) if os.path.exists(terrain_path) else []
    t0 = d["t"][0]
    t = d["t"] - t0

    print(f"run:     {run}")
    print(f"terrain: {terrain_path if terrain else '(none: scenario had no terrain section)'}")
    print(f"{'window':>9}  {'class':>8} {'wet':>5} {'c_lon':>6} | {'slip':>6} {'speed':>6} "
          f"{'cmd':>5} {'drift':>6}")
    for lo in np.arange(0, t[-1], a.window):
        m = (t >= lo) & (t < lo + a.window)
        if not m.any():
            continue
        ok = m & np.isfinite(d["slip_long"])
        slip = f"{np.median(d['slip_long'][ok]):+.3f}" if ok.any() else "   n/a"
        err = d["odom_err_xy"][m]
        err = f"{np.nanmax(err):.2f}" if np.isfinite(err).any() else "n/a"
        tw = [r for r in terrain if lo <= r[0] - t0 < lo + a.window]
        if tw:
            cls = Counter(r[1] for r in tw).most_common(1)[0][0]
            wet = f"{np.mean([r[2] for r in tw]):.2f}"
            clon = f"{np.mean([r[3] for r in tw]):.2f}"
        else:
            cls, wet, clon = "-", "-", "-"
        print(f"{lo:4.0f}-{lo + a.window:<4.0f}  {cls:>8} {wet:>5} {clon:>6} | {slip:>6} "
              f"{np.mean(d['gt_vx'][m]):6.2f} {np.mean(d['cmd_v'][m]):5.2f} {err:>6}")


if __name__ == "__main__":
    main()
