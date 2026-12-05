#!/usr/bin/env python3
"""Score navigation runs against ground truth (one row per run).

  loc       localisation the robot used: wio (its own estimate) or truth (oracle control)
  goals     goals truly reached: the robot centre came within --tol m of the goal during
            that goal's leg (from the previous believed arrival to this one + 2 s)
  believed  goals the planner thought it reached (its own pose estimate)
  miss@goal mean true distance from the goal when the planner believed it had arrived
  drift     own-pose error at the end of the run as % of the true path length
  time      sim time when the last goal was truly reached ("-" if not)
  path      true path length (m); speed = path / driving time
  contact   time (s) the robot's footprint (0.6 x 0.55 m box incl. wheels) overlapped an agent
            (vehicle: 1.0 x 0.6 m box along its heading; pedestrian: r 0.25 m cylinder)
  clear     smallest signed gap between those shapes (m; negative = overlap depth)
  tilt      largest |roll| / |pitch| (deg); steep = time with either > 15 deg
  stuck     longest time with true speed < 5 cm/s before finishing (s)

Goals are in the planner's map frame (the robot's start pose); they are placed in the world
with the true start pose, like the map in emap_eval.py.

  ros2 run dupe_sim_evaluation nav_eval.py                 # newest navigation run
  ros2 run dupe_sim_evaluation nav_eval.py --last 4        # e.g. the four nav_* scenarios
  ros2 run dupe_sim_evaluation nav_eval.py --last 4 --detail   # plus one line per goal leg

--detail, per leg: leg time, true miss and closest true approach, own-pose error at the
believed arrival, the planner's mean commanded speed vs the true speed (eff = true / commanded:
below 1 means slip or climbing), the mapper's own slip estimate over the leg (est, should
track eff), time above 15 deg tilt, and the mean planner solve time. "(open)" = the leg the
run ended on, "(n/s)" = not started (only with the goal list from the benchmark runner).
"""
import argparse
import glob
import math
import os
import sys

import warnings

import numpy as np

warnings.filterwarnings("ignore", message="Some errors were detected")  # cut-off last log line

LOGS = os.path.expanduser("~/dupe_sim_logs")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from footprint import clearance_series  # noqa: E402  exact robot / agent shapes


def load(path, **kw):
    return np.genfromtxt(path, delimiter=",", names=True, invalid_raise=False, **kw)


def evaluate(nav_path, a):
    stamp = os.path.basename(nav_path).replace("nav_", "", 1).replace(".csv", "")
    logs = os.path.dirname(os.path.abspath(nav_path))     # sibling logs of the same run
    run = os.path.join(logs, f"run_{stamp}.csv")
    snaps = sorted(glob.glob(os.path.join(logs, f"emap_{stamp}", "t_*.npz")))
    if not (os.path.exists(run) and snaps):
        return None
    nav = load(nav_path)
    nav = nav[np.isfinite(nav["t"])]
    gt = load(run)
    gt = gt[np.isfinite(gt["t"])]
    t0 = float(np.load(snaps[0])["init_t"])
    x0, y0 = np.interp(t0, gt["t"], gt["gt_x"]), np.interp(t0, gt["t"], gt["gt_y"])
    yaw0 = float(np.interp(t0, gt["t"], np.unwrap(gt["gt_yaw"])))
    c, s = math.cos(yaw0), math.sin(yaw0)

    def to_world(px, py):
        return x0 + c * px - s * py, y0 + s * px + c * py

    # goals in order (from the planner log) and when the planner believed it reached each
    goals, believed_t = [], []
    real = nav[np.isfinite(nav["gx"])]           # the final "done" row has no goal
    for gi in sorted(set(real["goal"].astype(int))):
        row = real[real["goal"] == gi][0]
        goals.append(to_world(row["gx"], row["gy"]))
        later = nav["t"][nav["goal"] > gi]
        believed_t.append(float(later[0]) if len(later) else None)
    # goals the planner never started (run ended first) only appear in the scenario file:
    # the benchmark runner passes them (a.goals, map frame) so they count as not reached
    all_goals = getattr(a, "goals", None) or []
    for gx_m, gy_m in all_goals[len(goals):]:
        goals.append(to_world(gx_m, gy_m))
        believed_t.append(None)

    # true goal arrivals, each within its own leg (so one miss doesn't void later goals)
    reached, legs, t_start = [], [], float(nav["t"][0])
    for (gx, gy), tb in zip(goals, believed_t):
        t_stop = (tb + 2.0) if tb is not None else float(gt["t"][-1])
        w = (gt["t"] >= t_start) & (gt["t"] <= t_stop)
        d = np.hypot(gt["gt_x"][w] - gx, gt["gt_y"][w] - gy)
        hit = np.flatnonzero(d < a.tol)
        if len(hit):
            reached.append(float(gt["t"][w][hit[0]]))
        legs.append((t_start, tb, float(d.min()) if len(d) else float("nan"), bool(len(hit))))
        t_start = tb if tb is not None else float("inf")   # after an open leg: never started

    # own-pose error along the run: planner's estimate (map frame -> world) vs ground truth
    ex, ey = to_world(nav["x"], nav["y"])
    tx, ty = np.interp(nav["t"], gt["t"], gt["gt_x"]), np.interp(nav["t"], gt["t"], gt["gt_y"])
    pose_err = np.hypot(ex - tx, ey - ty)
    miss = [math.hypot(np.interp(tb, gt["t"], gt["gt_x"]) - g[0],
                       np.interp(tb, gt["t"], gt["gt_y"]) - g[1])
            for g, tb in zip(goals, believed_t) if tb is not None]

    done = len(reached) == len(goals) and believed_t and believed_t[-1] is not None
    t_end = reached[-1] if done else float(gt["t"][-1])
    m = gt["t"] <= t_end
    path = float(np.sum(np.hypot(np.diff(gt["gt_x"][m]), np.diff(gt["gt_y"][m]))))
    dt = np.diff(gt["t"][m])
    speed = np.hypot(np.diff(gt["gt_x"][m]), np.diff(gt["gt_y"][m])) / np.maximum(dt, 1e-6)
    moving = gt["t"][m][1:] > 2.0
    slow = (speed < 0.05) & moving
    stuck, run_ = 0.0, 0.0
    for sl, d_ in zip(slow, dt):
        run_ = run_ + d_ if sl else 0.0
        stuck = max(stuck, run_)
    roll, pitch = np.degrees(np.abs(gt["gt_roll"][m])), np.degrees(np.abs(gt["gt_pitch"][m]))
    steep = float(np.sum(dt[(np.maximum(roll, pitch)[1:] > 15)]))

    contact, clear = 0.0, float("inf")
    ag_path = os.path.join(logs, f"agents_{stamp}.csv")
    if os.path.exists(ag_path):
        ag = np.genfromtxt(ag_path, delimiter=",", names=True, dtype=None, encoding=None,
                           invalid_raise=False)
        tt = gt["t"][m]
        ryaw = np.unwrap(gt["gt_yaw"][m])
        for n in sorted(set(ag["agent"])):
            d = ag[ag["agent"] == n]
            ax, ay = np.interp(tt, d["t"], d["x"]), np.interp(tt, d["t"], d["y"])
            ah = np.interp(tt, d["t"], np.unwrap(d["heading"]))
            cl = clearance_series(gt["gt_x"][m], gt["gt_y"][m], ryaw, ax, ay, ah,
                                  str(d["type"][0]))
            clear = min(clear, float(cl.min()))
            contact += float(np.sum(dt[cl[1:] < 0]))

    reg = None
    rp = os.path.join(logs, f"emap_{stamp}", "reg.csv")
    if os.path.exists(rp):
        try:
            reg = np.genfromtxt(rp, delimiter=",", names=True, invalid_raise=False)
            if reg.dtype.names is None or "slip" not in reg.dtype.names or reg.size < 2:
                reg = None
        except ValueError:
            reg = None
    detail = []
    for i, ((gx, gy), (ta, tb, dmin, ok)) in enumerate(zip(goals, legs)):
        if not math.isfinite(ta):           # never started (an earlier leg was still open)
            detail.append(dict(i=i, leg=float("nan"), est=float("nan"), believed=False, ok=False,
                               miss=float("nan"), dmin=float("nan"), perr=float("nan"),
                               cmd_v=float("nan"), true_v=float("nan"), steep=0.0,
                               solve=float("nan"), unstarted=True))
            continue
        tb_ = tb if tb is not None else float(nav["t"][-1])
        wn = (nav["t"] >= ta) & (nav["t"] <= tb_)
        wg = (gt["t"] >= ta) & (gt["t"] <= tb_)
        gx_, gy_ = gt["gt_x"][wg], gt["gt_y"][wg]
        true_v = (float(np.sum(np.hypot(np.diff(gx_), np.diff(gy_)))) / max(1e-6, tb_ - ta)
                  if wg.sum() > 1 else float("nan"))
        cmd_v = float(np.mean(np.abs(nav["v"][wn]))) if wn.any() else float("nan")
        tilt = np.degrees(np.maximum(np.abs(gt["gt_roll"][wg]), np.abs(gt["gt_pitch"][wg])))
        dtg = np.diff(gt["t"][wg])
        miss_i = (math.hypot(np.interp(tb, gt["t"], gt["gt_x"]) - gx,
                             np.interp(tb, gt["t"], gt["gt_y"]) - gy)
                  if tb is not None else float("nan"))
        est = float("nan")
        if reg is not None:
            wr = (reg["t"] >= ta) & (reg["t"] <= tb_)
            if wr.any():
                est = float(np.nanmean(reg["slip"][wr]))
        detail.append(dict(i=i, leg=tb_ - ta, est=est, believed=tb is not None, ok=ok, miss=miss_i,
                           dmin=dmin, perr=float(np.interp(tb_, nav["t"], pose_err)),
                           cmd_v=cmd_v, true_v=true_v,
                           steep=float(np.sum(dtg[tilt[1:] > 15])) if len(dtg) else 0.0,
                           solve=float(np.nanmean(nav["solve_ms"][wn])) if wn.any() else float("nan")))
    meta = os.path.join(logs, f"emap_{stamp}", "meta.txt")
    loc = "wio"
    if os.path.exists(meta):
        for line in open(meta):
            if line.startswith("localization="):
                loc = line.strip().split("=", 1)[1]
    run_path = float(np.sum(np.hypot(np.diff(gt["gt_x"][gt["t"] <= nav["t"][-1]]),
                                     np.diff(gt["gt_y"][gt["t"] <= nav["t"][-1]]))))

    return dict(stamp=stamp, loc=loc, detail=detail,
                n_reached=len(reached), n_goals=len(goals),
                n_believed=sum(tb is not None for tb in believed_t),
                t_done=t_end if done else float("nan"), pose_err_max=float(np.max(pose_err)),
                drift=100.0 * float(pose_err[-1]) / max(1.0, run_path),
                goals=f"{len(reached)}/{len(goals)}",
                believed=f"{sum(tb is not None for tb in believed_t)}/{len(goals)}",
                miss=np.mean(miss) if miss else float("nan"),
                time=f"{t_end:.1f}" if done else "-",
                path=path, speed=path / max(1e-6, float(np.sum(dt[moving]))),
                contact=contact, clear=clear, roll=float(roll.max()), pitch=float(pitch.max()),
                steep=steep, stuck=stuck)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("files", nargs="*")
    p.add_argument("--last", type=int, default=1)
    p.add_argument("--tol", type=float, default=0.75)
    p.add_argument("--detail", action="store_true", help="one line per goal leg")
    a = p.parse_args()
    files = a.files or sorted(glob.glob(os.path.join(LOGS, "nav_*.csv")),
                              key=os.path.getmtime)[-a.last:]
    if not files:
        raise SystemExit("no ~/dupe_sim_logs/nav_*.csv: run a nav_* scenario")
    print(" run              loc   goals believed miss@goal drift   time   path  speed  contact"
          "  clear  roll pitch steep  stuck")
    for f in files:
        r = evaluate(f, a)
        if r is None:
            print(f" {os.path.basename(f)}: missing run_ or emap_ logs")
            continue
        clear = f"{r['clear']:5.2f}" if math.isfinite(r["clear"]) else "    -"
        print(f" {r['stamp']:16s} {r['loc']:5s}  {r['goals']:>4s}  {r['believed']:>6s}"
              f"  {r['miss']:7.2f} m {r['drift']:4.1f}% {r['time']:>6s} {r['path']:5.1f}m"
              f" {r['speed']:5.2f}  {r['contact']:5.1f} s  {clear} {r['roll']:5.1f}"
              f" {r['pitch']:5.1f} {r['steep']:4.1f}s {r['stuck']:5.1f}s")
        if a.detail:
            print("     leg  reached   time   miss  closest  pose_err  cmd_v  true_v   eff"
                  "  est  steep  solve")
            for d in r["detail"]:
                eff = d["true_v"] / d["cmd_v"] if d["cmd_v"] > 1e-3 else float("nan")
                tag = ("yes" if d["ok"] else "no") + ("" if d["believed"] else
                                                      " (n/s)" if d.get("unstarted") else " (open)")
                print(f"     {d['i']:3d}  {tag:9s} {d['leg']:5.1f}s {d['miss']:5.2f}m"
                      f"  {d['dmin']:5.2f}m   {d['perr']:5.2f}m  {d['cmd_v']:5.2f}  {d['true_v']:5.2f}"
                      f"  {eff:4.2f} {d['est']:4.2f}  {d['steep']:4.1f}s {d['solve']:4.1f}ms")
    print(" (miss@goal: true distance when the planner believed it had arrived; drift: own-pose "
          "error / path; clear: m; roll/pitch: deg)")


if __name__ == "__main__":
    main()
