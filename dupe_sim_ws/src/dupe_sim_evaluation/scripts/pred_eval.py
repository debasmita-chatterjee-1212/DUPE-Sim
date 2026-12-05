#!/usr/bin/env python3
"""How good are the tracker's prediction radii? Coverage against ground truth.

For every confirmed track, scan and horizon h, the tracker logs (pred_<stamp>.csv) its
constant-velocity prediction of where the agent will be h s later, and three 95 % radii:
  rc   Kalman covariance, propagated without process noise   (what B2 uses)
  rcq  Kalman covariance + white-acceleration process noise   (the textbook model)
  rq   online conformal quantile of the track's own past errors (what B3 uses)
Here each prediction is matched to the true agent (nearest within --match m at prediction
time) and checked against that agent's true position at t + h, robot-relative (prediction vs
the robot's own pose estimate at t + h; truth vs the true robot), so the robot's drift does not
count: that is the geometry the planner acts on. A calibrated 95 % radius covers
95 % of predictions; above that is wasted margin, below is overconfidence.

  ros2 run dupe_sim_evaluation pred_eval.py              # latest run in ~/dupe_sim_logs
  ros2 run dupe_sim_evaluation pred_eval.py --last 2
  ros2 run dupe_sim_evaluation pred_eval.py --bench b1   # pooled over a benchmark's runs
"""
import argparse
import glob
import math
import os

import warnings

import numpy as np

warnings.filterwarnings("ignore", message="Some errors were detected")  # cut-off last log line

LOGS = os.path.expanduser("~/dupe_sim_logs")


def load(path, **kw):
    return np.genfromtxt(path, delimiter=",", names=True, invalid_raise=False, **kw)


def evaluate(pred_path, match=1.0, verbose=True, add=0.0):
    stamp = os.path.basename(pred_path).replace("pred_", "", 1).replace(".csv", "")
    logs = os.path.dirname(os.path.abspath(pred_path))
    run = os.path.join(logs, f"run_{stamp}.csv")
    agp = os.path.join(logs, f"agents_{stamp}.csv")
    snaps = sorted(glob.glob(os.path.join(logs, f"emap_{stamp}", "t_*.npz")))
    if not (os.path.exists(run) and os.path.exists(agp) and snaps):
        return None
    pr = load(pred_path)
    if pr.size < 2:
        return None
    pr = pr[np.isfinite(pr["x"])]
    if add:
        pr["rq"] = pr["rq"] + add          # what-if: a fixed offset on the conformal radius
    trp = os.path.join(logs, f"tracks_{stamp}.csv")
    if not os.path.exists(trp):
        return None
    sc = load(trp)
    sc = sc[(sc["id"] == 0) & np.isfinite(sc["robot_x"])]     # robot's own pose per scan (map)
    gt = load(run)
    gt = gt[np.isfinite(gt["t"])]
    ag = load(agp, dtype=None, encoding=None)

    # Robot-relative, as the planner sees it: the prediction relative to the robot's own pose
    # estimate at t + h, against the true agent relative to the true robot at t + h. So the
    # robot's own drift does not count (the planner plans in the same drifting frame).
    def est_pose(t):
        return (np.interp(t, sc["t"], sc["robot_x"]), np.interp(t, sc["t"], sc["robot_y"]),
                np.interp(t, sc["t"], np.unwrap(sc["robot_yaw"])))

    def true_pose(t):
        return (np.interp(t, gt["t"], gt["gt_x"]), np.interp(t, gt["t"], gt["gt_y"]),
                np.interp(t, gt["t"], np.unwrap(gt["gt_yaw"])))

    def rel(px, py, pose):
        x, y, yaw = pose
        c, s_ = np.cos(yaw), np.sin(yaw)
        dx, dy = px - x, py - y
        return c * dx + s_ * dy, -s_ * dx + c * dy

    th = pr["t"] + pr["h"]
    in_t = (pr["t"] >= sc["t"][0]) & (th <= min(sc["t"][-1], gt["t"][-1]))
    tr_rx, tr_ry = rel(pr["x"], pr["y"], est_pose(pr["t"]))           # track now
    pd_rx, pd_ry = rel(pr["x"] + pr["vx"] * pr["h"], pr["y"] + pr["vy"] * pr["h"],
                       est_pose(th))                                  # prediction, at t + h
    tp_now, tp_h = true_pose(pr["t"]), true_pose(th)
    names = sorted(set(ag["agent"]))
    best_d = np.full(len(pr), np.inf)
    gx, gy = np.full(len(pr), np.nan), np.full(len(pr), np.nan)
    kind = np.empty(len(pr), dtype=object)
    for n in names:
        d = ag[ag["agent"] == n]
        a_rx, a_ry = rel(np.interp(pr["t"], d["t"], d["x"]), np.interp(pr["t"], d["t"], d["y"]),
                         tp_now)
        dist = np.hypot(a_rx - tr_rx, a_ry - tr_ry)
        sel = (dist < best_d) & in_t & (th <= d["t"][-1])
        best_d[sel] = dist[sel]
        hx, hy = rel(np.interp(th, d["t"], d["x"]), np.interp(th, d["t"], d["y"]), tp_h)
        gx[sel], gy[sel] = hx[sel], hy[sel]
        kind[sel] = str(d["type"][0])
    px, py = pd_rx, pd_ry
    ok = (best_d <= match) & np.isfinite(gx)
    err = np.hypot(px - gx, py - gy)
    hs = sorted(set(pr["h"][ok]))
    res = {"h": hs, "n": [], "rc": [], "rcq": [], "rq": [], "rad_rc": [], "rad_rcq": [],
           "rad_rq": [], "err95": []}
    for h in hs:
        m = ok & (pr["h"] == h)
        res["n"].append(int(m.sum()))
        for k in ("rc", "rcq", "rq"):
            res[k].append(100 * float(np.mean(err[m] <= pr[k][m])))
            res["rad_" + k].append(float(np.mean(pr[k][m])))
        res["err95"].append(float(np.percentile(err[m], 95)))
    # per agent type, pooled over horizons
    by_kind = {}
    for kd in sorted(set(kind[ok])):
        m = ok & (kind == kd)
        by_kind[kd] = {k: 100 * float(np.mean(err[m] <= pr[k][m])) for k in ("rc", "rcq", "rq")}
        by_kind[kd]["rad_rq"] = float(np.mean(pr["rq"][m]))
    res["by_kind"] = by_kind
    res["all"] = {k: 100 * float(np.mean(err[ok] <= pr[k][ok])) for k in ("rc", "rcq", "rq")}
    res["all"].update({"rad_" + k: float(np.mean(pr[k][ok])) for k in ("rc", "rcq", "rq")})
    if "rr" in pr.dtype.names:          # relaxed radius (B4 tracker): target >= 80 %
        res["all"]["rr"] = 100 * float(np.mean(err[ok] <= pr["rr"][ok]))
        res["all"]["rad_rr"] = float(np.mean(pr["rr"][ok]))
    res["matched"] = 100 * float(np.mean(ok)) if len(ok) else float("nan")
    res["raw"] = (pr["h"][ok], err[ok], pr["rc"][ok], pr["rcq"][ok], pr["rq"][ok])
    if verbose:
        print_result(stamp, res)
    return res


def print_result(title, res):
    share = f" ({res['matched']:.0f}% of logged)" if res["matched"] == res["matched"] else ""
    print(f"\n{title}: {sum(res['n'])} predictions matched to agents{share}")
    print("    h   n      coverage (target 95%)        mean radius (m)        true 95% error")
    print("              rc     rcq    rq (conf)      rc    rcq    rq")
    for i, h in enumerate(res["h"]):
        print(f"  {h:3.1f} {res['n'][i]:6d}  {res['rc'][i]:4.0f}%  {res['rcq'][i]:4.0f}%  "
              f"{res['rq'][i]:4.0f}%        {res['rad_rc'][i]:5.2f} {res['rad_rcq'][i]:5.2f} "
              f"{res['rad_rq'][i]:5.2f}        {res['err95'][i]:5.2f}")
    a = res["all"]
    print(f"  all         {a['rc']:4.0f}%  {a['rcq']:4.0f}%  {a['rq']:4.0f}%        "
          f"{a['rad_rc']:5.2f} {a['rad_rcq']:5.2f} {a['rad_rq']:5.2f}")
    for kd, v in res["by_kind"].items():
        print(f"  {kd:10s}  {v['rc']:4.0f}%  {v['rcq']:4.0f}%  {v['rq']:4.0f}%"
              f"   (conformal radius {v['rad_rq']:.2f} m)")


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("files", nargs="*")
    p.add_argument("--last", type=int, default=1)
    p.add_argument("--bench", default="", help="pool all runs of a benchmark")
    p.add_argument("--match", type=float, default=1.0)
    p.add_argument("--add", type=float, default=0.0,
                   help="what-if: add this many m to the conformal radius rq")
    a = p.parse_args()
    if a.bench:
        files = sorted(glob.glob(os.path.expanduser(
            f"~/dupe_sim_logs/bench/{a.bench}/runs/pred_*.csv")))
    else:
        files = a.files or sorted(glob.glob(os.path.join(LOGS, "pred_*.csv")),
                                  key=os.path.getmtime)[-a.last:]
    if not files:
        raise SystemExit("no pred_*.csv: needs the Week 12 tracker (logs predictions)")
    if not a.bench:
        for f in files:
            evaluate(f, a.match, add=a.add)
        return
    # pooled over the benchmark
    H, E, RC, RCQ, RQ = [], [], [], [], []
    for f in files:
        r = evaluate(f, a.match, verbose=False, add=a.add)
        if r:
            h, e, rc, rcq, rq = r["raw"]
            H.append(h), E.append(e), RC.append(rc), RCQ.append(rcq), RQ.append(rq)
    if not H:
        raise SystemExit("nothing matched")
    H, E, RC, RCQ, RQ = map(np.concatenate, (H, E, RC, RCQ, RQ))
    res = {"h": sorted(set(H)), "n": [], "rc": [], "rcq": [], "rq": [], "rad_rc": [],
           "rad_rcq": [], "rad_rq": [], "err95": [], "by_kind": {}, "matched": float("nan")}
    for h in res["h"]:
        m = H == h
        res["n"].append(int(m.sum()))
        for k, R in (("rc", RC), ("rcq", RCQ), ("rq", RQ)):
            res[k].append(100 * float(np.mean(E[m] <= R[m])))
            res["rad_" + k].append(float(np.mean(R[m])))
        res["err95"].append(float(np.percentile(E[m], 95)))
    res["all"] = {k: 100 * float(np.mean(E <= R)) for k, R in (("rc", RC), ("rcq", RCQ), ("rq", RQ))}
    res["all"].update({"rad_" + k: float(np.mean(R)) for k, R in
                       (("rc", RC), ("rcq", RCQ), ("rq", RQ))})
    print_result(f"benchmark {a.bench} ({len(files)} runs)", res)


if __name__ == "__main__":
    main()
