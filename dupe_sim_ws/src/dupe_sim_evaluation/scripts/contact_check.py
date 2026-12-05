#!/usr/bin/env python3
"""Who hit whom? Every robot-agent contact (and near miss) in a run, with what each side
was doing and what the perception / planning stack knew at the time.

  ros2 run dupe_sim_evaluation contact_check.py b1            # all runs of benchmark b1
  ros2 run dupe_sim_evaluation contact_check.py b1 --near 0.1 # also gaps under 10 cm
  ros2 run dupe_sim_evaluation contact_check.py --last 2      # latest runs in ~/dupe_sim_logs

Per event (exact footprints, see footprint.py):
  t, dur      start of the overlap (sim s) and how long it lasted
  agent       which agent; depth = deepest overlap (m)
  robot v     robot's true speed (m/s) and its speed towards the agent ('->'), 1 s before
  agent v     agent's speed and its speed towards the robot
  cause       robot drove in / agent drove in / both closing / side-swipe (neither closing)
  tracked     was there a track within 1.5 m of the agent in the 1 s before, and since when
  pred dmin   the planner's predicted closest distance to any track at that moment (m)
  pose err    robot's own-pose error at that moment (m)
"""
import argparse
import glob
import math
import os
import sys

import warnings

import numpy as np

warnings.filterwarnings("ignore", message="Some errors were detected")  # cut-off last log line

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from footprint import clearance_series  # noqa: E402

LOGS = os.path.expanduser("~/dupe_sim_logs")


def load(path, **kw):
    return np.genfromtxt(path, delimiter=",", names=True, invalid_raise=False, **kw)


def check(logs, stamp, near):
    run = os.path.join(logs, f"run_{stamp}.csv")
    agp = os.path.join(logs, f"agents_{stamp}.csv")
    navp = os.path.join(logs, f"nav_{stamp}.csv")
    trp = os.path.join(logs, f"tracks_{stamp}.csv")
    snaps = sorted(glob.glob(os.path.join(logs, f"emap_{stamp}", "t_*.npz")))
    if not (os.path.exists(run) and os.path.exists(agp)):
        return None
    gt = load(run)
    gt = gt[np.isfinite(gt["t"])]
    ag = load(agp, dtype=None, encoding=None)
    nav = load(navp) if os.path.exists(navp) else None
    tr = load(trp) if os.path.exists(trp) else None
    if tr is not None:
        tr = tr[(tr["id"] > 0) & np.isfinite(tr["x"])]
    # map frame -> world (map origin = robot pose at the mapper's init time)
    if snaps:
        t0 = float(np.load(snaps[0])["init_t"])
    else:
        t0 = 1.0
    x0, y0 = np.interp(t0, gt["t"], gt["gt_x"]), np.interp(t0, gt["t"], gt["gt_y"])
    yaw0 = float(np.interp(t0, gt["t"], np.unwrap(gt["gt_yaw"])))
    c0, s0 = math.cos(yaw0), math.sin(yaw0)

    def world(px, py):
        return x0 + c0 * px - s0 * py, y0 + s0 * px + c0 * py

    tt, rx, ry = gt["t"], gt["gt_x"], gt["gt_y"]
    ryaw = np.unwrap(gt["gt_yaw"])
    events = []
    for name in sorted(set(ag["agent"])):
        d = ag[ag["agent"] == name]
        kind = str(d["type"][0])
        ax, ay = np.interp(tt, d["t"], d["x"]), np.interp(tt, d["t"], d["y"])
        ah = np.interp(tt, d["t"], np.unwrap(d["heading"]))
        cl = clearance_series(rx, ry, ryaw, ax, ay, ah, kind)
        bad = cl < near
        if not bad.any():
            continue
        # contiguous spells
        idx = np.flatnonzero(bad)
        spells = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)
        for sp in spells:
            i0, i1 = sp[0], sp[-1]
            t_on = float(tt[i0])
            depth = float(cl[sp].min())
            j = int(np.searchsorted(tt, t_on - 1.0))
            dtw = max(tt[i0] - tt[j], 1e-3)
            vr = np.array([rx[i0] - rx[j], ry[i0] - ry[j]]) / dtw
            va = np.array([ax[i0] - ax[j], ay[i0] - ay[j]]) / dtw
            u = np.array([ax[j] - rx[j], ay[j] - ry[j]])
            u = u / max(np.linalg.norm(u), 1e-6)
            r_close, a_close = float(vr @ u), float(-(va @ u))
            if r_close > 0.1 and a_close < 0.05:
                cause = "robot drove in"
            elif a_close > 0.1 and r_close < 0.05:
                cause = "agent drove in"
            elif r_close > 0.05 and a_close > 0.05:
                cause = "both closing"
            else:
                cause = "side-swipe"
            tracked, since = "-", ""
            if tr is not None and len(tr):
                twx, twy = world(tr["x"], tr["y"])
                axt = np.interp(tr["t"], d["t"], d["x"])
                ayt = np.interp(tr["t"], d["t"], d["y"])
                hit = np.hypot(twx - axt, twy - ayt) < 1.5
                win = hit & (tr["t"] >= t_on - 1.0) & (tr["t"] <= t_on)
                tracked = "yes" if win.any() else "NO"
                prior = hit & (tr["t"] <= t_on) & (tr["t"] >= t_on - 20.0)
                if prior.any() and win.any():
                    # start of the continuous tracked spell ending at t_on
                    ts = np.sort(tr["t"][prior])
                    gaps = np.flatnonzero(np.diff(ts) > 1.0)
                    start = ts[gaps[-1] + 1] if len(gaps) else ts[0]
                    since = f"{t_on - start:.1f}s"
            pred, perr, vcmd = float("nan"), float("nan"), float("nan")
            if nav is not None:
                k = int(np.clip(np.searchsorted(nav["t"], t_on), 0, len(nav) - 1))
                pred = float(nav["dmin_pred"][k])
                vcmd = float(nav["v"][k])
                ex, ey = world(nav["x"][k], nav["y"][k])
                perr = math.hypot(ex - np.interp(nav["t"][k], tt, rx),
                                  ey - np.interp(nav["t"][k], tt, ry))
            events.append(dict(t=t_on, dur=float(tt[i1] - tt[i0]), agent=name, kind=kind,
                               depth=depth, vr=float(np.linalg.norm(vr)), r_close=r_close,
                               va=float(np.linalg.norm(va)), a_close=a_close, cause=cause,
                               tracked=tracked, since=since, pred=pred, perr=perr,
                               vcmd=vcmd, contact=depth < 0))
    return sorted(events, key=lambda e: e["t"])


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("benchmark", nargs="?", help="benchmark name (all its runs with agents)")
    p.add_argument("--last", type=int, default=0, help="latest N runs in ~/dupe_sim_logs")
    p.add_argument("--near", type=float, default=0.0,
                   help="also list near misses with a gap below this (m)")
    a = p.parse_args()
    targets = []
    if a.benchmark:
        logs = os.path.expanduser(f"~/dupe_sim_logs/bench/{a.benchmark}/runs")
        for f in sorted(glob.glob(os.path.join(logs, "agents_*.csv"))):
            targets.append((logs, os.path.basename(f)[7:-4]))
    else:
        fs = sorted(glob.glob(os.path.join(LOGS, "agents_*.csv")))[-max(a.last, 1):]
        targets = [(LOGS, os.path.basename(f)[7:-4]) for f in fs]
    n_contact = 0
    for logs, stamp in targets:
        ev = check(logs, stamp, max(a.near, 0.0) if a.near > 0 else 0.0)
        if ev is None:
            continue
        nc = sum(e["contact"] for e in ev)
        n_contact += nc
        print(f"\n{stamp}: {nc} contact(s)" + (f", {len(ev) - nc} near miss(es)"
                                              if len(ev) > nc else ""))
        if not ev:
            continue
        print("      t    dur  agent       depth  robot v (->)  agent v (->)  cause"
              "            tracked (since)  pred dmin  pose err  cmd v")
        for e in ev:
            print(f"  {e['t']:6.1f} {e['dur']:5.1f}s  {e['agent']:10s} {e['depth']:+5.2f}m"
                  f"  {e['vr']:4.2f} ({e['r_close']:+4.2f})  {e['va']:4.2f} ({e['a_close']:+4.2f})"
                  f"  {e['cause']:15s}  {e['tracked']:3s} {e['since']:>7s}"
                  f"      {e['pred']:5.2f}    {e['perr']:5.2f}m  {e['vcmd']:4.2f}")
    print(f"\n{n_contact} contact event(s) in {len(targets)} run(s) "
          "(robot 0.6 x 0.55 m box incl. wheels; vehicle 1.0 x 0.6 m box; pedestrian r 0.25 m)")


if __name__ == "__main__":
    main()
