#!/usr/bin/env python3
"""Offline (split-conformal) calibration of the tracker's own position error.

B3's prediction radius has two parts (union bound, alpha/2 each):
  1. online: |prediction - the tracker's later estimate|, adaptive conformal per track (no
     ground truth needed, follows changing conditions);
  2. offline: |tracker estimate - true agent|, which the robot cannot observe online. It is
     estimated once from ground truth on calibration runs: this script.
The tracker adds the 97.5 % quantile of part 2 (est_err_q) to the online radius.

  ros2 run dupe_sim_evaluation calib_tracker.py b1                 # B1 dry runs of b1 (default)
  ros2 run dupe_sim_evaluation calib_tracker.py b1 --where weather=dry,localization=truth
  ros2 run dupe_sim_evaluation calib_tracker.py b1 --dry-run       # print, don't write

Writes ~/.dupe_sim/tracker_calib.yaml, which object_tracker.py reads at start-up. Errors are
robot-relative (what the planner sees), matched within 1 m, agents within 15 m. Calibrate on
conditions you then *test* away from (dry here: rain is the shift the online part must absorb).
"""
import argparse
import csv
import os
import sys
import types

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("benchmark")
    p.add_argument("--where", default="planner=B1,weather=dry",
                   help="comma-separated key=value filters on results.csv / factors")
    p.add_argument("--alpha", type=float, default=0.025, help="miss rate of this part")
    p.add_argument("--dry-run", action="store_true")
    a = p.parse_args()

    import track_eval
    bdir = os.path.expanduser(f"~/dupe_sim_logs/bench/{a.benchmark}")
    with open(os.path.join(bdir, "results.csv")) as f:
        rows = [r for r in csv.DictReader(f) if r["status"].startswith("ok")]
    cond = dict(kv.split("=", 1) for kv in a.where.split(",") if "=" in kv)

    def keep(r):
        fac = dict(kv.split("=", 1) for kv in (r.get("factors") or "").split(";") if "=" in kv)
        allk = {**r, **fac}
        return all(allk.get(k) == v for k, v in cond.items())

    sel = [r for r in rows if keep(r)]
    grid = track_eval.HeightGrid(os.path.expanduser("~/.dupe_sim/height_513_s7.bin"))
    args = types.SimpleNamespace(range=15.0, match=1.0)
    errs, used = [], []
    for r in sel:
        tp = os.path.join(bdir, "runs", f"tracks_{r['run_id']}.csv")
        if not os.path.exists(tp):
            continue
        s = track_eval.evaluate(tp, args, grid, verbose=False)
        if s is not None and len(s["pos_err"]):
            errs.append(s["pos_err"])
            used.append(r["run_id"])
    if not errs:
        raise SystemExit(f"no tracked runs match {cond}")
    e = np.concatenate(errs)
    n = len(e)
    # split-conformal quantile with the finite-sample correction
    k = min(n, int(np.ceil((n + 1) * (1 - a.alpha))))
    q = float(np.sort(e)[k - 1])
    print(f"{len(used)} runs ({', '.join(used)})")
    print(f"{n} matched track-agent pairs; robot-relative position error: median "
          f"{np.median(e):.2f} m, 95 % {np.percentile(e, 95):.2f} m, "
          f"{100 * (1 - a.alpha):.1f} % (conformal) {q:.2f} m")
    if a.dry_run:
        return
    out = os.path.expanduser("~/.dupe_sim/tracker_calib.yaml")
    with open(out, "w") as f:
        yaml.safe_dump({"est_err_q": round(q, 3), "alpha": a.alpha, "n": n,
                        "benchmark": a.benchmark, "where": a.where, "runs": used}, f,
                       sort_keys=False)
    print(f"wrote {out}: est_err_q = {q:.3f} m (object_tracker adds it to the conformal radius)")


if __name__ == "__main__":
    main()
