#!/usr/bin/env python3
"""Slip calibration: measure longitudinal slip versus ramp slope and slip compliance.

For every (slope, compliance) pair it runs the ramp world headless with the ramp_climb
scenario, then takes the median slip while the robot is on the ramp at a steady speed.
The result is the table that maps terrain classes to compliance values.

  ros2 run dupe_sim_evaluation calibrate_slip.py                    # full sweep (~25 min)
  ros2 run dupe_sim_evaluation calibrate_slip.py --slopes 0 10 --compliance 0 1   # quick
  ros2 run dupe_sim_evaluation calibrate_slip.py --analyze-only     # re-read existing logs

Runs already logged are skipped, so an interrupted sweep can simply be restarted.
Output: ~/dupe_sim_logs/calibration/calibration.csv and a printed table.
"""
import argparse
import csv
import os
import subprocess
import time

import numpy as np

OUT = os.path.expanduser("~/dupe_sim_logs/calibration")


def run_once(slope, comp, log_path, timeout):
    cmd = ["ros2", "launch", "dupe_sim_gazebo", "sim.launch.py", "world:=ramp",
           f"ramp_deg:={slope:g}", "scenario:=ramp_climb", f"slip_lon:={comp:g}",
           f"slip_lat:={comp:g}", "headless:=true", f"log_file:={log_path}"]
    with open(log_path.replace(".csv", ".launch.txt"), "w") as out:
        try:
            subprocess.run(cmd, stdout=out, stderr=subprocess.STDOUT, timeout=timeout)
        except subprocess.TimeoutExpired:
            print("    timed out")
    # Gazebo sometimes crashes on exit; make sure nothing is left before the next run.
    subprocess.run(["pkill", "-f", "gz sim"], capture_output=True)
    subprocess.run(["pkill", "-f", "parameter_bridge"], capture_output=True)
    time.sleep(2)


def analyze(log_path, slope):
    d = np.genfromtxt(log_path, delimiter=",", names=True)
    if d.size < 50:
        return None
    pitch = np.degrees(np.abs(d["gt_pitch"]))
    steady = (d["cmd_v"] > 0.3) & np.isfinite(d["slip_long"])
    if slope > 0:
        on_ramp = np.abs(pitch - slope) < 1.5
    else:
        on_ramp = (d["gt_x"] > 1.0) & (d["gt_x"] < 10.0)
    m = steady & on_ramp
    if m.sum() < 25:
        return {"samples": int(m.sum()), "slip_median": np.nan, "slip_p90": np.nan,
                "speed": np.nan, "reached_top": False}
    return {"samples": int(m.sum()),
            "slip_median": float(np.median(d["slip_long"][m])),
            "slip_p90": float(np.percentile(d["slip_long"][m], 90)),
            "speed": float(np.mean(d["gt_vx"][m])),
            "reached_top": bool(d["gt_z"].max() > 0.9 * 14.0 * np.sin(np.radians(slope)))
            if slope > 0 else True}


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--slopes", type=float, nargs="+", default=[0, 5, 10, 15, 20])
    p.add_argument("--compliance", type=float, nargs="+", default=[0, 0.25, 0.5, 1.0, 2.0])
    p.add_argument("--timeout", type=float, default=150.0, help="s per run")
    p.add_argument("--analyze-only", action="store_true")
    a = p.parse_args()
    os.makedirs(OUT, exist_ok=True)

    rows = []
    pairs = [(s, c) for s in a.slopes for c in a.compliance]
    for i, (slope, comp) in enumerate(pairs, 1):
        log_path = os.path.join(OUT, f"run_ramp{slope:g}_c{comp:g}.csv")
        if not a.analyze_only and not os.path.exists(log_path):
            print(f"[{i}/{len(pairs)}] slope {slope:g} deg, compliance {comp:g} ...", flush=True)
            run_once(slope, comp, log_path, a.timeout)
        if not os.path.exists(log_path):
            print(f"    no log for slope {slope:g}, compliance {comp:g}")
            continue
        r = analyze(log_path, slope)
        if r is None:
            print(f"    log too short: {log_path}")
            continue
        rows.append({"slope_deg": slope, "compliance": comp, **r})

    if not rows:
        return
    with open(os.path.join(OUT, "calibration.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    comps = sorted({r["compliance"] for r in rows})
    print("\nmedian longitudinal slip (rows: slope, columns: compliance); * = did not reach top")
    print("slope  " + "".join(f"{c:>9g}" for c in comps))
    for s in sorted({r["slope_deg"] for r in rows}):
        cells = []
        for c in comps:
            r = next((r for r in rows if r["slope_deg"] == s and r["compliance"] == c), None)
            if r is None or np.isnan(r["slip_median"]):
                cells.append(f"{'n/a':>9}")
            else:
                cells.append(f"{r['slip_median']:>8.3f}{'*' if not r['reached_top'] else ' '}")
        print(f"{s:>4g}°  " + "".join(cells))
    print(f"\nwrote {os.path.join(OUT, 'calibration.csv')}")


if __name__ == "__main__":
    main()
