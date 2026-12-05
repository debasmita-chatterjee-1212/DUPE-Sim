#!/usr/bin/env python3
"""How much did the robot disrupt the agents? (week 14)

With reactive agents (scenario agent_reaction) contacts all but vanish for every planner: the
pedestrians do the avoiding. This scores the cost the robot puts on them instead, from the
agents log (true agent motion), the ground-truth robot pose and the run's scenario copy:

  slow_s    agent-seconds lost to slowing down for the robot: sum over agents of the integral
            of max(0, 1 - v / v_intent) dt. 1.0 = one agent standing still for one second.
            v_intent = the speed the agent would have had without reacting (logged by the
            plugin since week 14, columns intent_heading / intent_speed), so slopes and
            waypoint braking cancel exactly. Older logs (no intent columns): v_intent = the
            agent's median speed while the robot is > 6 m away, counted while it is within
            4 m; that version also picks up terrain effects (~16 agent-s per run in b4 enc_dry).
  deflect_m metres of avoidance forced on the agents: integral of |v_actual - v_intent| dt
            (vectors; slowing and sidestepping together) while the robot is within 4.5 m (agents
            react within 4 m). Needs the intent columns.
  dev_ms    path deviation of the waypoint agents (they walk / drive straight lines): integral of
            the lateral offset from their own nominal leg (beyond a 0.1 m tolerance), in m x s.
            The nominal leg is rebuilt from the log the way the plugin moves them: from the point
            where the agent switched waypoint (within 0.3 m of it) straight to the next one.
  dev_max   largest such offset (m)
  intrude_s pedestrian-seconds inside personal space: robot footprint within 0.5 m of a
            pedestrian's body (exact footprints, footprint.py)

Non-reactive agents (enc_dry) ignore the robot, so there slow_s and dev_ms should be ~0: that
is the check that the metric measures the robot and not the agents' own motion. intrude_s is
meaningful in both.

  ros2 run dupe_sim_evaluation disruption.py b4            # score every run, add to results.csv
  ros2 run dupe_sim_evaluation disruption.py b4 --print    # also print per run
"""
import argparse
import csv
import glob
import math
import os
import sys
import warnings

import numpy as np
import yaml

warnings.filterwarnings("ignore", message="Some errors were detected")  # cut-off last log line

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from footprint import clearance_series  # noqa: E402

NEAR, FAR = 4.0, 6.0          # robot within NEAR: may react; beyond FAR: free speed
DEV_TOL = 0.1
PERSONAL = 0.5
FIELDS = ["disrupt_slow_s", "disrupt_deflect_m", "disrupt_dev_ms", "disrupt_dev_max",
          "disrupt_intrude_s"]


def load(path, **kw):
    return np.genfromtxt(path, delimiter=",", names=True, invalid_raise=False, **kw)


WP_SWITCH = 0.3 + 0.05       # plugin switches waypoint within 0.3 m (+ log sampling)


def leg_offset(x, y, wps):
    """Lateral offset of each sample from the agent's nominal leg: the straight line from where
    it switched to its current target waypoint to that waypoint (replaying the plugin)."""
    w = np.asarray(wps, float)
    tgt = 0
    start = np.array([x[0], y[0]])
    off = np.zeros(len(x))
    for i in range(len(x)):
        p = np.array([x[i], y[i]])
        if np.hypot(*(w[tgt] - p)) < WP_SWITCH:
            start, tgt = p, (tgt + 1) % len(w)
        a, b = start, w[tgt]
        ab = b - a
        L2 = float(ab @ ab)
        if L2 < 1e-9:
            continue
        s = min(1.0, max(0.0, float((p - a) @ ab) / L2))
        off[i] = math.hypot(*(p - (a + s * ab)))
    return off


def evaluate(runs_dir, rid, scen_path):
    run = os.path.join(runs_dir, f"run_{rid}.csv")
    agp = os.path.join(runs_dir, f"agents_{rid}.csv")
    if not (os.path.exists(run) and os.path.exists(agp)):
        return None
    gt = load(run)
    gt = gt[np.isfinite(gt["t"])]
    ag = load(agp, dtype=None, encoding=None)
    if gt.size < 2 or ag.size < 2:
        return None
    spec = {}
    if scen_path and os.path.exists(scen_path):
        with open(scen_path) as f:
            sc = yaml.safe_load(f) or {}
        spec = {a["name"]: a for a in sc.get("agents") or []}
    slow = dev = devmax = intr = defl = 0.0
    intent = "intent_speed" in (ag.dtype.names or ())
    if not intent:
        defl = float("nan")
    for name in sorted(set(ag["agent"])):
        d = ag[ag["agent"] == name]
        d = d[np.isfinite(d["t"]) & np.isfinite(d["x"])]
        if len(d) < 3:
            continue
        t = d["t"]
        dt = np.diff(t, append=t[-1])
        dt = np.clip(dt, 0.0, 0.5)
        kind = str(d["type"][0])
        rx, ry = np.interp(t, gt["t"], gt["gt_x"]), np.interp(t, gt["t"], gt["gt_y"])
        ryaw = np.interp(t, gt["t"], np.unwrap(gt["gt_yaw"]))
        dist = np.hypot(d["x"] - rx, d["y"] - ry)
        v = d["speed"]
        far = dist > FAR
        if intent:
            vi = d["intent_speed"]
            # agents react only within their reaction range (4 m): elsewhere actual and intent
            # differ only for one log sample at a wall bounce, which is not the robot's doing
            nr = dist < NEAR + 0.5
            ok = np.isfinite(vi) & (vi > 0.05) & nr
            slow += float((np.maximum(0.0, 1.0 - v[ok] / vi[ok]) * dt[ok]).sum())
            hi, ha = d["intent_heading"], d["heading"]
            dvx = v * np.cos(ha) - vi * np.cos(hi)
            dvy = v * np.sin(ha) - vi * np.sin(hi)
            g = np.isfinite(dvx) & np.isfinite(dvy) & nr
            defl += float((np.hypot(dvx[g], dvy[g]) * dt[g]).sum())
        elif far.sum() >= 10:
            vf = float(np.median(v[far]))
            if vf > 0.05:
                m = dist < NEAR
                slow += float((np.maximum(0.0, 1.0 - v[m] / vf) * dt[m]).sum())
        wps = (spec.get(name) or {}).get("waypoints")
        if wps and len(wps) >= 2:
            e = np.maximum(0.0, leg_offset(d["x"], d["y"], wps) - DEV_TOL)
            dev += float((e * dt).sum())
            devmax = max(devmax, float(e.max()))
        if kind == "pedestrian":
            cl = clearance_series(rx, ry, ryaw, d["x"], d["y"], np.unwrap(d["heading"]), kind,
                                  near=PERSONAL + 0.2)
            intr += float(dt[cl < PERSONAL].sum())
    return dict(disrupt_slow_s=slow, disrupt_deflect_m=defl, disrupt_dev_ms=dev,
                disrupt_dev_max=devmax, disrupt_intrude_s=intr)


def scen_for(out_dir, rid):
    c = glob.glob(os.path.join(out_dir, "scen", rid, "*.yaml"))
    return c[0] if c else None


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bench", help="benchmark name (results in ~/dupe_sim_logs/bench/<name>)")
    p.add_argument("--print", action="store_true", help="print every run")
    a = p.parse_args()
    out_dir = os.path.expanduser(f"~/dupe_sim_logs/bench/{a.bench}")
    res = os.path.join(out_dir, "results.csv")
    if not os.path.exists(res):
        raise SystemExit(f"no {res}")
    with open(res) as f:
        rd = csv.DictReader(f)
        fields = list(rd.fieldnames)
        rows = list(rd)
    for k in FIELDS:
        if k not in fields:
            fields.append(k)
    runs_dir = os.path.join(out_dir, "runs")
    n = 0
    agg = {}
    for r in rows:
        if not r.get("status", "").startswith("ok"):
            continue
        m = evaluate(runs_dir, r["run_id"], scen_for(out_dir, r["run_id"]))
        if m is None:
            continue
        r.update({k: (f"{v:.3f}" if math.isfinite(v) else "") for k, v in m.items()})
        n += 1
        agg.setdefault((r["planner"], r["scenario"]), []).append(m)
        if a.print:
            print(f"  {r['run_id']:32s} slow {m['disrupt_slow_s']:6.1f} s  deflect "
                  f"{m['disrupt_deflect_m']:5.1f} m  dev "
                  f"{m['disrupt_dev_ms']:6.1f} m.s (max {m['disrupt_dev_max']:4.2f} m)  "
                  f"personal space {m['disrupt_intrude_s']:5.1f} s")
    with open(res + ".tmp", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    os.replace(res + ".tmp", res)
    print(f"{a.bench}: disruption scored for {n} runs -> {res}")
    print("planner  scenario    n   slow s  deflect m   dev m.s  dev max m  personal-space s"
          "   (means)")
    for (pl, sc), ms in sorted(agg.items(), key=lambda kv: (kv[0][1], kv[0][0])):
        mean = {k: np.mean([m[k] for m in ms]) for k in FIELDS}
        print(f"{pl:8s} {sc:10s} {len(ms):3d}  {mean['disrupt_slow_s']:6.1f}  "
              f"{mean['disrupt_deflect_m']:8.1f}  "
              f"{mean['disrupt_dev_ms']:8.1f}  {mean['disrupt_dev_max']:8.2f}  "
              f"{mean['disrupt_intrude_s']:10.1f}")


if __name__ == "__main__":
    main()
