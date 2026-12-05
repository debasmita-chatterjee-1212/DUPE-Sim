#!/usr/bin/env python3
"""Why does the robot's height estimate drift? Reads the mapper's per-scan log (wio.csv)
next to the ground truth, in time windows:

  corr %     scans in which the height correction found mapped ground to use
  z err      robot height estimate - true height                       (cm)
  raw/m      height error the raw integration (speed x tilt) adds per metre driven (cm/m)
  ground err mapped ground under the robot - true ground under the robot (cm): if this is
             as large as z err, the correction is copying an error already in the map
  gap        estimate - mapped ground before correcting (cm): what the correction removes
  reg        height shift applied by scan-to-map registration in the window (cm), and the
             mean number of map cells each scan was aligned against

  ros2 run dupe_sim_evaluation wio_diag.py                 # newest emap_<ts>
  ros2 run dupe_sim_evaluation wio_diag.py --last 2
"""
import argparse
import glob
import os
import sys

import numpy as np
from ament_index_python.packages import get_package_prefix

sys.path.insert(0, os.path.join(get_package_prefix("dupe_sim_gazebo"), "lib", "dupe_sim_gazebo"))
from terrain_model import HeightGrid  # noqa: E402

LOGS = os.path.expanduser("~/dupe_sim_logs")


def diag(emap_dir, grid, window):
    stamp = os.path.basename(emap_dir.rstrip("/")).replace("emap_", "", 1)
    run = os.path.join(os.path.dirname(emap_dir.rstrip("/")), f"run_{stamp}.csv")
    wio = os.path.join(emap_dir, "wio.csv")
    if not (os.path.exists(run) and os.path.exists(wio)):
        print(f"{emap_dir}: needs wio.csv (mapper from 2026-11-29 evening on) and {run}")
        return
    g = np.genfromtxt(run, delimiter=",", names=True)
    d = np.genfromtxt(wio, delimiter=",", names=True, invalid_raise=False)
    d = d[np.isfinite(d["t"])]
    snaps = sorted(glob.glob(os.path.join(emap_dir, "t_*.npz")))
    t0 = float(np.load(snaps[0])["init_t"]) if snaps else float(d["t"][0])
    z0 = np.interp(t0, g["t"], g["gt_z"])
    gz = np.interp(d["t"], g["t"], g["gt_z"])
    gx = np.interp(d["t"], g["t"], g["gt_x"])
    gy = np.interp(d["t"], g["t"], g["gt_y"])
    z_err = d["z"] + z0 - gz
    raw_err = d["z_raw"] + z0 - gz
    ground_true = grid.height(gx, gy)
    ground_err = d["ground"] + z0 - ground_true            # nan where not corrected
    gap = d["dz"] / 0.3                                     # dz = gain * gap (default gain)
    dist = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(gx), np.diff(gy)))])

    reg = None
    if os.path.exists(os.path.join(emap_dir, "reg.csv")):
        reg = np.genfromtxt(os.path.join(emap_dir, "reg.csv"), delimiter=",", names=True,
                            invalid_raise=False)
        reg = reg[np.isfinite(reg["t"])]
    print(f"\nmapper log: {wio}\n   t     | corr %   z err   raw/m  ground err    gap | cells |"
          "   reg  cells")
    t = np.floor(d["t"][0] / window) * window
    while t <= d["t"][-1]:
        m = (d["t"] >= t) & (d["t"] < t + window)
        if m.sum() > 1:
            c = m & (d["corrected"] > 0)
            dd = dist[m][-1] - dist[m][0]
            raw_rate = (raw_err[m][-1] - raw_err[m][0]) / dd if dd > 0.5 else float("nan")
            ge = np.nanmean(ground_err[c]) * 100 if c.any() else float("nan")
            gp = np.mean(gap[c]) * 100 if c.any() else float("nan")
            print(f"  {t:4.0f}-{t + window:<4.0f}| {100 * c.sum() / m.sum():5.0f}  "
                  f"{np.mean(z_err[m]) * 100:+6.1f}  {raw_rate * 100:+6.1f}    {ge:+7.1f}  "
                  f"{gp:+6.1f} | {np.mean(d['n_cells'][m]):5.0f} | " + (
                      f"{reg['dz'][(reg['t'] >= t) & (reg['t'] < t + window)].sum() * 100:+6.1f} "
                      f"{np.mean(reg['cells'][(reg['t'] >= t) & (reg['t'] < t + window)]):6.0f}"
                      if reg is not None and ((reg['t'] >= t) & (reg['t'] < t + window)).any()
                      else "     -      -"))
        t += window


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("dirs", nargs="*")
    p.add_argument("--last", type=int, default=1)
    p.add_argument("--window", type=float, default=5.0)
    p.add_argument("--px", type=int, default=513)
    p.add_argument("--seed", type=int, default=7)
    a = p.parse_args()
    dirs = a.dirs or sorted(glob.glob(os.path.join(LOGS, "emap_*")), key=os.path.getmtime)[-a.last:]
    grid = HeightGrid(os.path.expanduser(f"~/.dupe_sim/height_{a.px}_s{a.seed}.bin"))
    for d in dirs:
        diag(d, grid, a.window)


if __name__ == "__main__":
    main()
