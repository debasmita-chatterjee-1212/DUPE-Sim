#!/usr/bin/env python3
"""Score the robot's elevation map against the true terrain, over time.

The map lives in the robot's own frame (its pose at start-up, from wheel-inertial odometry).
It is placed in the world with the TRUE start pose, so every later error is the robot's:
sensor noise, rain, and pose drift.

Per snapshot (every 5 s of sim time):
  drift    how far the robot's own pose estimate is from the truth (horizontal / vertical)
  cells    mapped cells; near = within --near m of the robot (what a planner uses)
  RMSE     height error of the map; bias = mean error
  2sig     fraction of cells whose true error is within 2 x the map's own sigma
           (95 % if the map's uncertainty were honest)
  robot-relative (near cells): heights measured from the robot, as a local planner uses them:
           e_rel = (map height - robot's own height estimate) - (true height - true robot
           height). Removes the shared vertical offset of map and pose (absolute height is
           unobservable without GPS); horizontal drift still counts.

  ros2 run dupe_sim_evaluation emap_eval.py                  # newest run
  ros2 run dupe_sim_evaluation emap_eval.py --last 2         # newest two (e.g. dry, rain)
  ros2 run dupe_sim_evaluation emap_eval.py ~/dupe_sim_logs/emap_<ts>
"""
import argparse
import glob
import zipfile
import math
import os
import sys

import numpy as np
from ament_index_python.packages import get_package_prefix

sys.path.insert(0, os.path.join(get_package_prefix("dupe_sim_gazebo"), "lib", "dupe_sim_gazebo"))
from terrain_model import HeightGrid  # noqa: E402

LOGS = os.path.expanduser("~/dupe_sim_logs")


def load_gt(path):
    d = np.genfromtxt(path, delimiter=",", names=True)
    return d["t"], d["gt_x"], d["gt_y"], d["gt_z"], d["gt_yaw"]


def interp_gt(gt, t):
    ts, x, y, z, yaw = gt
    return (np.interp(t, ts, x), np.interp(t, ts, y), np.interp(t, ts, z),
            np.interp(t, ts, np.unwrap(yaw)))


def stats(e, sig, bias=True):
    if e.size == 0:
        return "     -       -      -     -"
    rmse = math.sqrt(float(np.mean(e ** 2)))
    b = f"{np.mean(e) * 100:+7.1f}" if bias else f"{np.percentile(np.abs(e), 95) * 100:7.1f}"
    return f"{rmse * 100:6.1f} {b} {np.mean(np.abs(e) <= 2 * sig) * 100:5.0f}%"


def evaluate(emap_dir, grid, near, verbose=True):
    stamp = os.path.basename(emap_dir.rstrip("/")).replace("emap_", "", 1)
    run = os.path.join(os.path.dirname(emap_dir.rstrip("/")), f"run_{stamp}.csv")
    snaps = sorted(glob.glob(os.path.join(emap_dir, "t_*.npz")))
    if not snaps or not os.path.exists(run):
        print(f"{emap_dir}: no snapshots or no matching {os.path.basename(run)}")
        return None
    gt = load_gt(run)
    rows = []
    out = print if verbose else (lambda *a, **k: None)
    out(f"\nmap: {emap_dir}\nground truth: {run}")
    out(f"    t  | drift xy   z  |  all: cells   RMSE    bias  2sig | near<{near:.0f}m: cells"
          "   RMSE    bias  2sig | robot-relative: RMSE    p95  2sig | sigma | calibrated:"
          " c  sigma  2sig")
    for path in snaps:
        try:
            with np.load(path) as z:
                s = {k: z[k] for k in z.files}      # decompress everything now
            _ = s["n"], s["mu"], s["var"]
        except Exception:
            # snapshot cut short at shutdown, or corrupted (truncated / overwritten zip
            # stream, zlib error): skip it
            continue
        n, res, half = int(s["n"]), float(s["resolution"]), float(s["half"])
        t, t0 = float(s["t"]), float(s["init_t"])
        x0, y0, z0, yaw0 = interp_gt(gt, t0)
        known = np.flatnonzero(np.isfinite(s["var"]))
        if known.size == 0:
            continue
        cx = (known % n + 0.5) * res - half
        cy = (known // n + 0.5) * res - half
        c, si = math.cos(yaw0), math.sin(yaw0)
        wx, wy = x0 + c * cx - si * cy, y0 + si * cx + c * cy
        e = s["mu"][known] + z0 - grid.height(wx, wy)
        sig = np.sqrt(s["var"][known])
        # conformally calibrated sigma (mapper's online scale), if the snapshot has one
        if "calib" in s and "calib_r" in s and float(s["calib_r"]) > 0:
            cc, rr = float(s["calib"]), float(s["calib_r"])
            v_ = s["var"][known].astype(float)
            sig_cal = np.sqrt(np.maximum(v_, cc * cc * (v_ + rr) - rr))
        else:
            cc, sig_cal = float("nan"), sig
        # robot: estimated (WIO, mapped to world) vs true
        px, py, pz = s["wio_pose"][:3]
        ex, ey, ez = x0 + c * px - si * py, y0 + si * px + c * py, z0 + pz
        tx, ty, tz, _ = interp_gt(gt, t)
        drift_xy, drift_z = math.hypot(ex - tx, ey - ty), ez - tz
        m = np.hypot(wx - tx, wy - ty) <= near
        e_rel = e[m] - drift_z
        ok_rel = m.any()
        rows.append((t, drift_xy, drift_z,
                     float(np.sqrt(np.mean(e[m] ** 2))) if ok_rel else np.nan,
                     float(np.sqrt(np.mean(e_rel ** 2))) if ok_rel else np.nan,
                     float(np.mean(np.abs(e_rel) <= 2 * sig[m])) * 100 if ok_rel else np.nan,
                     float(np.median(sig[m])) if ok_rel else np.nan,
                     float(np.mean(np.abs(e_rel) <= 2 * sig_cal[m])) * 100 if ok_rel else np.nan,
                     float(np.median(sig_cal[m])) if ok_rel else np.nan, cc))
        out(f"{t:6.1f} | {drift_xy * 100:6.1f} {drift_z * 100:+6.1f} | {known.size:10d} "
              f"{stats(e, sig)} | {int(m.sum()):11d} {stats(e[m], sig[m])} | "
              f"               {stats(e_rel, sig[m], bias=False)} | "
              f"{np.median(sig[m]) * 100 if m.any() else 0:4.1f}  |"
              f" {cc:5.1f} {rows[-1][8] * 100 if ok_rel else 0:5.1f} {rows[-1][7] if ok_rel else 0:4.0f}%")
    out("  (drift and errors in cm; sigma = median map sigma near the robot, cm; calibrated = the"
        " mapper's online conformal scale c and the resulting sigma / 2sig)")
    if not rows:
        return None
    r = np.array(rows, dtype=float)
    return dict(drift_xy_max=float(np.nanmax(r[:, 1])), drift_xy_end=float(r[-1, 1]),
                drift_z_end=float(r[-1, 2]), near_rmse=float(np.nanmean(r[:, 3])),
                rel_rmse=float(np.nanmean(r[:, 4])), rel_2sig=float(np.nanmean(r[:, 5])),
                sigma=float(np.nanmean(r[:, 6])), rel_2sig_cal=float(np.nanmean(r[:, 7])),
                sigma_cal=float(np.nanmean(r[:, 8])), calib_c=float(np.nanmean(r[:, 9])))


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("dirs", nargs="*")
    p.add_argument("--last", type=int, default=1)
    p.add_argument("--near", type=float, default=10.0)
    p.add_argument("--px", type=int, default=513)
    p.add_argument("--seed", type=int, default=7)
    a = p.parse_args()
    dirs = a.dirs or sorted(glob.glob(os.path.join(LOGS, "emap_*")), key=os.path.getmtime)[-a.last:]
    if not dirs:
        raise SystemExit("no ~/dupe_sim_logs/emap_* directories: was the mapper running?")
    grid = HeightGrid(os.path.expanduser(f"~/.dupe_sim/height_{a.px}_s{a.seed}.bin"))
    if not grid.valid:
        print("warning: no height grid found; scoring against flat ground z = 0")
    for d in dirs:
        evaluate(d, grid, a.near)


if __name__ == "__main__":
    main()
