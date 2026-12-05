#!/usr/bin/env python3
"""Summarise the agents of a run, or compare the agents of two runs.

  ros2 run dupe_sim_evaluation agents_check.py                 # newest agents log
  ros2 run dupe_sim_evaluation agents_check.py --compare       # newest two logs, per-agent diff
  ros2 run dupe_sim_evaluation agents_check.py ~/dupe_sim_logs/agents_<ts>.csv

Per agent: distance travelled, mean speed per terrain class (dry and wet separately),
height range (terrain following), and for --compare the largest position difference.
"""
import argparse
import csv
import glob
import os
from collections import defaultdict

import numpy as np


def load(path):
    rows = defaultdict(list)
    with open(path) as f:
        for r in csv.DictReader(f):
            try:
                rows[r["agent"]].append((float(r["t"]), float(r["x"]), float(r["y"]),
                                         float(r["z"]), float(r["speed"]), r["class"],
                                         float(r["wetness"]), r["type"]))
            except (TypeError, ValueError, KeyError):
                continue  # incomplete last line
    return rows


def newest(n):
    logs = sorted(glob.glob(os.path.expanduser("~/dupe_sim_logs/agents_*.csv")),
                  key=os.path.getmtime)
    if len(logs) < n:
        raise SystemExit(f"need {n} agents log(s) in ~/dupe_sim_logs")
    return logs[-n:]


def summary(path):
    data = load(path)
    print(f"agents log: {path}")
    print(f"{'agent':>6} {'type':>10} {'dist m':>7} {'z range m':>11}  mean speed by class (dry / wet)")
    for name in sorted(data):
        a = np.array([r[:5] for r in data[name]])
        dist = np.hypot(np.diff(a[:, 1]), np.diff(a[:, 2])).sum()
        by = defaultdict(list)
        for r in data[name]:
            by[(r[5], r[6] > 0.5)].append(r[4])
        cells = []
        for cls in sorted({k[0] for k in by}):
            dry = f"{np.mean(by[(cls, False)]):.2f}" if by[(cls, False)] else "-"
            wet = f"{np.mean(by[(cls, True)]):.2f}" if by[(cls, True)] else "-"
            cells.append(f"{cls} {dry}/{wet}")
        print(f"{name:>6} {data[name][0][7]:>10} {dist:7.1f} {a[:, 3].min():5.2f}-{a[:, 3].max():<5.2f}  "
              + ",  ".join(cells))


def compare(p1, p2):
    d1, d2 = load(p1), load(p2)
    print(f"reference: {os.path.basename(p1)}\ncompared:  {os.path.basename(p2)}")
    worst = 0.0
    for name in sorted(set(d1) & set(d2)):
        a, b = np.array([r[:3] for r in d1[name]]), np.array([r[:3] for r in d2[name]])
        t = np.arange(max(a[0, 0], b[0, 0]), min(a[-1, 0], b[-1, 0]), 0.02)
        dx = np.interp(t, a[:, 0], a[:, 1]) - np.interp(t, b[:, 0], b[:, 1])
        dy = np.interp(t, a[:, 0], a[:, 2]) - np.interp(t, b[:, 0], b[:, 2])
        m = float(np.hypot(dx, dy).max()) if t.size else float("nan")
        worst = max(worst, m)
        print(f"  {name}: max position difference {m * 100:.1f} cm")
    print(f"worst: {worst * 100:.1f} cm")


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("logs", nargs="*")
    p.add_argument("--compare", action="store_true")
    a = p.parse_args()
    if a.compare:
        p1, p2 = a.logs if len(a.logs) == 2 else newest(2)
        compare(p1, p2)
    else:
        summary(a.logs[0] if a.logs else newest(1)[0])


if __name__ == "__main__":
    main()
