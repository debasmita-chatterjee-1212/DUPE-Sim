#!/usr/bin/env python3
"""Path-following quality of a run (platform M2): how far the TRUE robot strayed from the path.

For scenarios with mission: {kind: path, points: [...]} the path is the polyline
start [0, 0] -> points (map frame = world frame at the start pad). From the ground-truth pose
(run_<id>.csv) it computes, until the mission ends (all points believed passed, or time out):

  xte_mean / xte_p95 / xte_max   cross-track error: distance from the path (m), with the
                                 progress along the path tracked monotonically (same rule as
                                 the planner's PathTracker, on the true pose)
  done_pct                       how much of the path's length was covered (%)
  success / t_done               path missions succeed when the planner reports the path done
                                 AND the true robot is then within END_TOL of the path's end
                                 AND >= 95 % of the path was covered. (nav_eval's per-goal
                                 check does not fit paths: a vertex counts as passed when the
                                 progress along the path passes it, which can happen while
                                 the robot is 1-2 m to the side avoiding someone.)

For goal missions (mission: {kind: goals, points: [...]}) it only measures the detour: the
largest distance of the true robot from the straight route start -> goal 1 -> goal 2 ...
(route_dev_max, m; route_dev_mean = average over the run). Success stays nav_eval's.

  ros2 run dupe_sim_evaluation path_eval.py <runs_dir> <run_id> <scenario.yaml>
"""
import math
import os
import sys
import warnings

import numpy as np
import yaml

warnings.filterwarnings("ignore", message="Some errors were detected")

FIELDS = ["path_xte_mean", "path_xte_p95", "path_xte_max", "path_done_pct",
          "route_dev_mean", "route_dev_max"]
END_TOL = 0.75


class Polyline:
    def __init__(self, pts):
        self.P = np.asarray(pts, float)
        seg = np.diff(self.P, axis=0)
        self.seglen = np.hypot(seg[:, 0], seg[:, 1])
        self.cum = np.concatenate([[0.0], np.cumsum(self.seglen)])
        self.L = float(self.cum[-1])

    def project(self, x, y, s_lo, s_hi):
        best = (s_lo, math.inf)
        for i in range(len(self.seglen)):
            a0, a1 = self.cum[i], self.cum[i + 1]
            if a1 < s_lo or a0 > s_hi or self.seglen[i] < 1e-9:
                continue
            a, b = self.P[i], self.P[i + 1]
            ab = b - a
            f = min(1.0, max(0.0, ((x - a[0]) * ab[0] + (y - a[1]) * ab[1]) / self.seglen[i] ** 2))
            sp = min(s_hi, max(s_lo, a0 + f * self.seglen[i]))
            g = (sp - a0) / self.seglen[i]
            q = a + g * ab
            d = math.hypot(x - q[0], y - q[1])
            if d < best[1]:
                best = (sp, d)
        return best


def evaluate(runs_dir, rid, scen_path):
    if not scen_path or not os.path.exists(scen_path):
        return None
    with open(scen_path) as f:
        sc = yaml.safe_load(f) or {}
    mi = sc.get("mission") or {}
    if mi.get("kind") not in ("path", "goals") or not mi.get("points"):
        return None
    run = os.path.join(runs_dir, f"run_{rid}.csv")
    if not os.path.exists(run):
        return None
    gt = np.genfromtxt(run, delimiter=",", names=True, invalid_raise=False)
    gt = gt[np.isfinite(gt["t"]) & np.isfinite(gt["gt_x"])]
    if gt.size < 2:
        return None
    t_end = gt["t"][-1]
    t_done = None
    navp = os.path.join(runs_dir, f"nav_{rid}.csv")
    if os.path.exists(navp):              # the mission ends when the planner says done
        nav = np.genfromtxt(navp, delimiter=",", names=True, invalid_raise=False)
        if nav.size > 1:
            done = nav[~np.isfinite(nav["gx"])]
            if len(done):
                t_end = t_done = float(done["t"][0])
            t0 = float(nav["t"][0])
            gt = gt[gt["t"] >= t0]
    gt = gt[gt["t"] <= t_end]
    pl = Polyline([[0.0, 0.0]] + [list(p) for p in mi["points"]])
    if mi["kind"] == "goals":           # detour from the straight route; nav_eval scores success
        dev = [pl.project(x, y, 0.0, pl.L)[1] for x, y in zip(gt["gt_x"], gt["gt_y"])]
        if not dev:
            return None
        return dict(route_dev_mean=float(np.mean(dev)), route_dev_max=float(np.max(dev)))
    s, xte = 0.0, []
    for x, y in zip(gt["gt_x"], gt["gt_y"]):
        sp, d = pl.project(x, y, max(0.0, s - 0.5), s + 3.0)
        s = max(s, sp)
        xte.append(d)
    xte = np.array(xte) if xte else np.array([np.nan])
    done_pct = 100.0 * s / pl.L if pl.L > 0 else float("nan")
    end_d = (math.hypot(gt["gt_x"][-1] - pl.P[-1][0], gt["gt_y"][-1] - pl.P[-1][1])
             if len(gt) else float("inf"))
    ok = t_done is not None and end_d <= END_TOL and done_pct >= 95.0
    return dict(success=1 if ok else 0, t_done=t_done if ok else float("nan"),
                path_xte_mean=float(np.nanmean(xte)),
                path_xte_p95=float(np.nanpercentile(xte, 95)),
                path_xte_max=float(np.nanmax(xte)),
                path_done_pct=done_pct)


def main():
    if len(sys.argv) != 4:
        raise SystemExit(__doc__)
    m = evaluate(*sys.argv[1:])
    if m is None:
        raise SystemExit("not a path or goal mission, or logs missing")
    if "route_dev_max" in m:
        print(f"detour from the route: max {m['route_dev_max']:.2f} m, "
              f"mean {m['route_dev_mean']:.2f} m")
        return
    print(f"cross-track error: mean {m['path_xte_mean']:.2f} m, 95 % {m['path_xte_p95']:.2f} m, "
          f"max {m['path_xte_max']:.2f} m; path covered {m['path_done_pct']:.0f} %")


if __name__ == "__main__":
    main()
