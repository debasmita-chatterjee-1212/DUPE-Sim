#!/usr/bin/env python3
"""Summarise a benchmark's results.csv: one row per condition, mean +- 95 % CI over seeds.

  ros2 run dupe_sim_evaluation bench_summary.py b1            # by condition
  ros2 run dupe_sim_evaluation bench_summary.py b1 --by weather,localization   # main effects

Columns (mean over the seeds that finished, +- half-width of the 95 % t confidence interval):
  n         finished runs (of planned)
  goals     true goals reached (of 4); full = % of runs that reached all of them
  t_done    completion time (s), over the runs that reached every goal
  drift     own-pose error at the end, % of path; pose_max = worst own-pose error (m)
  clear     closest clearance to an agent (m, minimum over the seeds); contact = contact events
            (in brackets: at fault, i.e. the robot itself moving towards the agent); older results
            without event counts show the number of runs with contact
  map_rel   map height error relative to the robot, near it (cm); map_2sig = % of map cells
            whose true error is within 2 sigma (95 % if the map is calibrated)
  map_2sig_cal  the same with the mapper's conformally calibrated sigma
  trk_vis   recall of visible agents (%); trk_2sig = % of track errors inside the 95 % ellipse
  pred_cov  % of agent positions (true, h = 0.1-2.5 s ahead) inside the 95 % prediction radius:
            Kalman covariance (B2's margin) / online conformal (B3's margin); target 95

Also writes summary.md (the same tables, as markdown) next to results.csv.
"""
import argparse
import csv
import math
import os
from collections import OrderedDict, defaultdict

T95 = [12.71, 4.30, 3.18, 2.78, 2.57, 2.45, 2.36, 2.31, 2.26, 2.23, 2.20, 2.18, 2.16, 2.14,
       2.13, 2.12, 2.11, 2.10, 2.09, 2.09, 2.08, 2.07, 2.07, 2.06, 2.06, 2.06, 2.05, 2.05,
       2.05, 2.04]


def f(v):
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def mci(vals, scale=1.0, fmt="{:.2f}"):
    v = [x * scale for x in vals if x is not None]
    if not v:
        return "-"
    m = sum(v) / len(v)
    if len(v) < 2:
        return fmt.format(m)
    sd = math.sqrt(sum((x - m) ** 2 for x in v) / (len(v) - 1))
    h = T95[min(len(v) - 1, len(T95)) - 1] * sd / math.sqrt(len(v))
    return f"{fmt.format(m)} ± {fmt.format(h)}"


def factors(r):
    out = {"planner": r["planner"], "scenario": r["scenario"], "localization": r["localization"]}
    for kv in (r.get("factors") or "").split(";"):
        if "=" in kv:
            k, v = kv.split("=", 1)
            out[k] = v
    return out


COLS = ["n", "goals", "full", "t_done", "drift %", "pose_max m", "clear m", "contact",
        "map_rel cm", "map_2sig %", "map_2sig_cal %", "trk_vis %", "trk_2sig %",
        "pred_cov cov/conf %"]


def summarise(rows, planned):
    ok = [r for r in rows if r["status"].startswith("ok")]
    g = [f(r["n_reached"]) for r in ok]
    ng = next((f(r["n_goals"]) for r in ok if f(r["n_goals"])), None)
    full = [f(r["success"]) for r in ok]
    clear = [f(r["clearance"]) for r in ok if f(r["clearance"]) is not None]
    contact = sum(1 for r in ok if (f(r["contact_s"]) or 0) > 0)
    ev = [f(r.get("contact_events")) for r in ok]
    af = [f(r.get("contact_atfault")) for r in ok]
    if any(x is not None for x in ev):
        contact_txt = f"{int(sum(x or 0 for x in ev))} ({int(sum(x or 0 for x in af))})"
    else:
        contact_txt = f"{contact}"
    has_agents = any(r.get("trk_recall") for r in ok)
    return OrderedDict([
        ("n", f"{len(ok)}/{planned}"),
        ("goals", mci(g, fmt="{:.1f}") + (f" /{ng:.0f}" if ng else "")),
        ("full", f"{100 * sum(x for x in full if x is not None) / len(ok):.0f}%" if ok else "-"),
        ("t_done", mci([f(r["t_done"]) for r in ok], fmt="{:.0f}")),
        ("drift %", mci([f(r["drift_pct"]) for r in ok], fmt="{:.1f}")),
        ("pose_max m", mci([f(r["pose_err_max"]) for r in ok])),
        ("clear m", f"{min(clear):.2f}" if clear else "-"),
        ("contact", contact_txt if has_agents else "-"),
        ("map_rel cm", mci([f(r["map_rel_rmse"]) for r in ok], scale=100, fmt="{:.1f}")),
        ("map_2sig %", mci([f(r["map_rel_2sig"]) for r in ok], fmt="{:.0f}")),
        ("map_2sig_cal %", mci([f(r.get("map_rel_2sig_cal")) for r in ok], fmt="{:.0f}")),
        ("trk_vis %", mci([f(r["trk_recall_vis"]) for r in ok], fmt="{:.0f}") if has_agents else "-"),
        ("trk_2sig %", mci([f(r["trk_2sig"]) for r in ok], fmt="{:.0f}") if has_agents else "-"),
        ("pred_cov cov/conf %", pcov(ok)),
    ])


def pcov(ok):
    rc = [f(r.get("pred_cov_rc")) for r in ok]
    rq = [f(r.get("pred_cov_rq")) for r in ok]
    rc, rq = [x for x in rc if x is not None], [x for x in rq if x is not None]
    if not rc:
        return "-"
    return f"{sum(rc) / len(rc):.0f} / {sum(rq) / len(rq):.0f}"


def table(title, keys, groups, planned):
    head = keys + COLS
    lines = [[*k, *summarise(v, planned[k]).values()] for k, v in groups.items()]
    w = [max(len(str(x)) for x in [h] + [ln[i] for ln in lines]) for i, h in enumerate(head)]
    txt = [title, "  ".join(h.ljust(w[i]) for i, h in enumerate(head))]
    txt += ["  ".join(str(x).ljust(w[i]) for i, x in enumerate(ln)) for ln in lines]
    md = [f"### {title}", "", "| " + " | ".join(head) + " |",
          "|" + "|".join(" --- " for _ in head) + "|"]
    md += ["| " + " | ".join(str(x) for x in ln) + " |" for ln in lines]
    return "\n".join(txt), "\n".join(md)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("benchmark", help="benchmark name (or a results.csv path)")
    p.add_argument("--by", default="planner,scenario,localization",
                   help="comma-separated factors to group by (scenario factors from the "
                        "benchmark file count too, e.g. weather, agents)")
    a = p.parse_args()
    path = (a.benchmark if a.benchmark.endswith(".csv")
            else os.path.expanduser(f"~/dupe_sim_logs/bench/{a.benchmark}/results.csv"))
    if not os.path.exists(path):
        raise SystemExit(f"no {path}: run bench_run.py first")
    with open(path) as fh:
        rows = list(csv.DictReader(fh))
    keys = [k.strip() for k in a.by.split(",") if k.strip()]
    groups, planned = OrderedDict(), defaultdict(int)
    for r in sorted(rows, key=lambda r: tuple(factors(r).get(k, "") for k in keys)):
        k = tuple(factors(r).get(k, "-") for k in keys)
        groups.setdefault(k, []).append(r)
        planned[k] += 1
    failed = [r["run_id"] for r in rows if not r["status"].startswith("ok")]
    txt, md = table(f"{os.path.basename(os.path.dirname(path))}: by {', '.join(keys)} "
                    f"(mean ± 95% CI over seeds)", keys, groups, planned)
    print(txt)
    if failed:
        print(f"\nnot finished / failed ({len(failed)}): " + ", ".join(failed))
    out = os.path.join(os.path.dirname(path), "summary.md" if a.by == p.get_default("by")
                       else f"summary_by_{'_'.join(keys)}.md")
    with open(out, "w") as fh:
        fh.write(md + "\n")
        if failed:
            fh.write(f"\nNot finished / failed: {', '.join(failed)}\n")
    print(f"\n(markdown: {out})")


if __name__ == "__main__":
    main()
