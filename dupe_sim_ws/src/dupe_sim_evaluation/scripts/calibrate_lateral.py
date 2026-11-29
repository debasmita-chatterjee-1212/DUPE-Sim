#!/usr/bin/env python3
"""Lateral slip calibration: crab angle versus side-slope angle and lateral compliance.

The robot drives straight along +x across a slope that rises to its left. Gravity pushes it
downhill (-y); with lateral wheel slip it then moves at a small angle to where it points
(the crab angle). Longitudinal compliance is held at 0 so only lateral slip acts.

  ros2 run dupe_sim_evaluation calibrate_lateral.py                   # full sweep (~20 min)
  ros2 run dupe_sim_evaluation calibrate_lateral.py --slopes 0 10 --compliance 0 1   # quick
  ros2 run dupe_sim_evaluation calibrate_lateral.py --analyze-only

Reported per run: median crab angle (deg, negative = downhill), tan(crab) (the lateral slip
ratio), heading drift over the run (deg) and total downhill displacement (m).
Output: ~/dupe_sim_logs/calibration/lateral.csv and a printed table.
"""
import argparse
import csv
import math
import os
import subprocess
import time

import numpy as np

OUT = os.path.expanduser("~/dupe_sim_logs/calibration")


def run_once(slope, comp, log_path, timeout):
    cmd = ["ros2", "launch", "dupe_sim_gazebo", "sim.launch.py", "world:=side_slope",
           f"ramp_deg:={slope:g}", "scenario:=side_traverse", "slip_lon:=0",
           f"slip_lat:={comp:g}", "headless:=true", f"log_file:={log_path}"]
    with open(log_path.replace(".csv", ".launch.txt"), "w") as out:
        try:
            subprocess.run(cmd, stdout=out, stderr=subprocess.STDOUT, timeout=timeout)
        except subprocess.TimeoutExpired:
            print("    timed out")
    subprocess.run(["pkill", "-f", "gz sim"], capture_output=True)
    subprocess.run(["pkill", "-f", "parameter_bridge"], capture_output=True)
    time.sleep(2)


def analyze(log_path, lag=10):
    d = np.genfromtxt(log_path, delimiter=",", names=True)
    if d.size < 100:
        return None
    t, x, y, yaw = d["t"], d["gt_x"], d["gt_y"], d["gt_yaw"]
    # horizontal velocity from positions over `lag` samples (0.2 s at 50 Hz)
    dt = t[lag:] - t[:-lag]
    vx = (x[lag:] - x[:-lag]) / dt
    vy = (y[lag:] - y[:-lag]) / dt
    psi = 0.5 * (yaw[lag:] + yaw[:-lag])
    v_lon = np.cos(psi) * vx + np.sin(psi) * vy
    v_lat = -np.sin(psi) * vx + np.cos(psi) * vy
    steady = (d["cmd_v"][lag:] > 0.3) & (t[lag:] - t[0] > 6.0) & (v_lon > 0.1)
    if steady.sum() < 50:
        return {"samples": int(steady.sum()), "crab_deg": np.nan, "tan_crab": np.nan,
                "heading_drift_deg": np.nan, "downhill_m": np.nan}
    crab = np.arctan2(v_lat[steady], v_lon[steady])
    moving = d["cmd_v"] > 0.3
    yaw_moving = np.unwrap(yaw[moving])
    return {"samples": int(steady.sum()),
            "crab_deg": float(np.degrees(np.median(crab))),
            "tan_crab": float(np.tan(np.median(crab))),
            "heading_drift_deg": float(np.degrees(yaw_moving[-1] - yaw_moving[0])),
            "downhill_m": float(-(y[moving][-1] - y[moving][0]))}


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--slopes", type=float, nargs="+", default=[0, 5, 10, 15])
    p.add_argument("--compliance", type=float, nargs="+", default=[0, 0.25, 0.5, 1.0, 2.0])
    p.add_argument("--timeout", type=float, default=150.0)
    p.add_argument("--analyze-only", action="store_true")
    a = p.parse_args()
    os.makedirs(OUT, exist_ok=True)

    rows = []
    pairs = [(s, c) for s in a.slopes for c in a.compliance]
    for i, (slope, comp) in enumerate(pairs, 1):
        log_path = os.path.join(OUT, f"run_side{slope:g}_clat{comp:g}.csv")
        if not a.analyze_only and not os.path.exists(log_path):
            print(f"[{i}/{len(pairs)}] side slope {slope:g} deg, lateral compliance {comp:g} ...",
                  flush=True)
            run_once(slope, comp, log_path, a.timeout)
        if not os.path.exists(log_path):
            print(f"    no log for slope {slope:g}, compliance {comp:g}")
            continue
        r = analyze(log_path)
        if r is None:
            print(f"    log too short: {log_path}")
            continue
        rows.append({"slope_deg": slope, "compliance_lat": comp, **r})

    if not rows:
        return
    with open(os.path.join(OUT, "lateral.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    comps = sorted({r["compliance_lat"] for r in rows})
    slopes = sorted({r["slope_deg"] for r in rows})
    for key, title, fmt in [
        ("tan_crab", "lateral slip ratio = tan(crab angle), negative = downhill", "{:>9.3f}"),
        ("heading_drift_deg", "heading drift over the run (deg)", "{:>9.1f}"),
        ("downhill_m", "downhill displacement over the run (m)", "{:>9.2f}"),
    ]:
        print(f"\n{title}  (rows: slope, columns: lateral compliance)")
        print("slope  " + "".join(f"{c:>9g}" for c in comps))
        for s in slopes:
            cells = []
            for c in comps:
                r = next((r for r in rows if r["slope_deg"] == s and r["compliance_lat"] == c),
                         None)
                v = r[key] if r else float("nan")
                cells.append(f"{'n/a':>9}" if not math.isfinite(v) else fmt.format(v))
            print(f"{s:>4g}°  " + "".join(cells))
    print(f"\nprediction if lateral slip follows the longitudinal law: "
          f"|tan(crab)| ~ 1.46 * c * sin(slope), e.g. {1.46 * math.sin(math.radians(10)):.3f} "
          "at 10 deg, c = 1")
    print(f"wrote {os.path.join(OUT, 'lateral.csv')}")


if __name__ == "__main__":
    main()
