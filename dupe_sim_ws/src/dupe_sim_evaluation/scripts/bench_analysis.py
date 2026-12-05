#!/usr/bin/env python3
"""Statistics and figures for the DUPE-Sim study (no simulation; reads the benchmarks' logs).

  ros2 run dupe_sim_evaluation bench_analysis.py                    # b1 + b2 -> bench/analysis/
  ros2 run dupe_sim_evaluation bench_analysis.py --loc b1 --plan b2 --boot 5000
  ros2 run dupe_sim_evaluation bench_analysis.py --plan b3          # -> bench/analysis_b3/

Two studies:
  localisation study (--loc, default b1; planner B1 only): factorial weather x localisation x
    agents. Main effects and the weather x localisation interaction on goals reached, full
    success, own-pose drift and map calibration (2sig), with 95 % bootstrap CIs (runs resampled
    within each cell; effects computed from cell means, so unequal cell sizes are fine).
  planner study (--plan, default b2; own localisation): B2, B3, B3L vs B1 and against each other,
    PAIRED by scenario and seed (same terrain, weather and agent motion). Mean paired difference,
    95 % paired-bootstrap CI and a sign-flip permutation p-value, Holm-corrected within each
    outcome. Plus prediction coverage per horizon pooled over all agent runs.

Writes bench/analysis/report.md (all tables), effects_*.csv and fig1-fig5 (.png and .pdf):
  fig1  localisation x weather: goals reached and map 2sig (interaction plot)
  fig2  agent prediction radii: coverage and mean radius per horizon (covariance, covariance +
        process noise, conformal)
  fig3  map calibration: 2sig raw vs calibrated, dry vs rain
  fig4  safety vs time: at-fault contacts per agent run vs completion time (agents, dry)
  fig5  goals reached per planner and scenario (every run shown)
"""
import argparse
import csv
import glob
import math
import os
import sys
from collections import defaultdict

import warnings

import numpy as np

warnings.filterwarnings("ignore", message="Some errors were detected")  # cut-off last log line

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

BENCH = os.path.expanduser("~/dupe_sim_logs/bench")
PLANNERS = ["B1", "B2", "B3", "B3L", "B4"]
# colour follows the method across all figures (validated categorical slots 1-3; B1 / raw /
# baseline neutral grey); markers repeat the identity so colour is never the only cue
# B4 near-black: the only addition that keeps all-pairs CVD / normal-vision separation from the
# four others (validated); like B1 it is a neutral, so its marker (P) also carries identity
COL = {"B1": "#7a7a7a", "B2": "#257de0", "B3": "#f47230", "B3L": "#00b894", "B4": "#191919",
       "rc": "#257de0", "rcq": "#191919", "rq": "#f47230", "raw": "#7a7a7a", "cal": "#f47230",
       "truth": "#191919", "wio": "#7a7a7a"}
MRK = {"B1": "o", "B2": "s", "B3": "D", "B3L": "^", "B4": "P", "rc": "s", "rcq": "x", "rq": "D",
       "raw": "o", "cal": "D", "truth": "o", "wio": "s"}
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"


# --------------------------------------------------------------------------- data
def load(name):
    p = os.path.join(BENCH, name, "results.csv")
    if not os.path.exists(p):
        raise SystemExit(f"no {p}")
    rows = []
    with open(p) as f:
        for r in csv.DictReader(f):
            if not r["status"].startswith("ok"):
                continue
            for kv in (r.get("factors") or "").split(";"):
                if "=" in kv:
                    k, v = kv.split("=", 1)
                    r[k] = v
            rows.append(r)
    return rows


def has_agents(r):
    return r.get("agents", "none") != "none"


def timing_run(r):
    """Runs whose completion time is compared: dry runs with agents (nav_agents_dry, enc_dry)."""
    return has_agents(r) and r.get("weather") == "dry"


def num(r, k):
    try:
        v = float(r.get(k, ""))
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def outcome(r, k):
    if k == "atfault_rate":
        return num(r, "contact_atfault")
    if k == "cal_gain":
        a, b = num(r, "map_rel_2sig_cal"), num(r, "map_rel_2sig")
        return None if a is None or b is None else a - b
    return num(r, k)


# --------------------------------------------------------------------------- statistics
def mean_ci(v, boot, rng):
    v = np.array([x for x in v if x is not None], dtype=float)
    if len(v) == 0:
        return np.nan, np.nan, np.nan, 0
    if len(v) == 1:
        return v[0], np.nan, np.nan, 1
    bs = rng.choice(v, size=(boot, len(v))).mean(1)
    return float(v.mean()), float(np.percentile(bs, 2.5)), float(np.percentile(bs, 97.5)), len(v)


def factorial(rows, y, boot, rng):
    """Cell-mean effects for weather, localization, agents and weather x localization."""
    cells = defaultdict(list)
    for r in rows:
        v = outcome(r, y)
        if v is not None:
            cells[(r["weather"], r["localization"], r["agents"])].append(v)
    keys = sorted(cells)
    if len(keys) < 4:
        return []
    arrays = {k: np.array(v) for k, v in cells.items()}

    def effects(means):
        def avg(cond):
            m = [means[k] for k in keys if cond(k)]
            return np.mean(m) if m else np.nan
        e = {
            "weather (rain - dry)": avg(lambda k: k[0] == "rain") - avg(lambda k: k[0] == "dry"),
            "localisation (wio - truth)": avg(lambda k: k[1] == "wio") - avg(lambda k: k[1] == "truth"),
            "agents (mixed - none)": avg(lambda k: k[2] == "mixed") - avg(lambda k: k[2] == "none"),
        }
        inter = []
        for ag in ("none", "mixed"):
            try:
                inter.append((means[("rain", "wio", ag)] - means[("rain", "truth", ag)])
                             - (means[("dry", "wio", ag)] - means[("dry", "truth", ag)]))
            except KeyError:
                pass
        e["weather x localisation"] = np.mean(inter) if inter else np.nan
        loc_in = {}
        for w in ("dry", "rain"):
            d = [means[(w, "wio", ag)] - means[(w, "truth", ag)] for ag in ("none", "mixed")
                 if (w, "wio", ag) in means and (w, "truth", ag) in means]
            loc_in[w] = np.mean(d) if d else np.nan
        e["localisation effect in dry"] = loc_in["dry"]
        e["localisation effect in rain"] = loc_in["rain"]
        return e

    point = effects({k: a.mean() for k, a in arrays.items()})
    bs = defaultdict(list)
    for _ in range(boot):
        e = effects({k: rng.choice(a, len(a)).mean() for k, a in arrays.items()})
        for n, v in e.items():
            bs[n].append(v)
    out = []
    for n, v in point.items():
        b = np.array(bs[n])
        b = b[np.isfinite(b)]
        if not len(b) or not np.isfinite(v):
            continue
        p = min(1.0, 2 * min(np.mean(b <= 0), np.mean(b >= 0)))
        out.append(dict(effect=n, estimate=v, lo=np.percentile(b, 2.5), hi=np.percentile(b, 97.5),
                        p_boot=p))
    return out


def paired(rows, a, b, y, scen_filter, boot, rng, n_perm=20000):
    """Mean of (a - b) over runs paired by scenario and seed."""
    by = {}
    for r in rows:
        if scen_filter and not scen_filter(r):
            continue
        by[(r["planner"], r["scenario"], r["seed"])] = r
    d = []
    for (pl, sc, sd), r in by.items():
        if pl != a or (b, sc, sd) not in by:
            continue
        va, vb = outcome(r, y), outcome(by[(b, sc, sd)], y)
        if va is not None and vb is not None:
            d.append(va - vb)
    d = np.array(d, dtype=float)
    if len(d) < 2:
        return None
    bs = rng.choice(d, size=(boot, len(d))).mean(1)
    if np.allclose(d, 0):
        p = 1.0
    else:
        signs = rng.choice([-1.0, 1.0], size=(n_perm, len(d)))
        perm = np.abs((signs * d).mean(1))
        p = float((np.sum(perm >= abs(d.mean()) - 1e-12) + 1) / (n_perm + 1))
    return dict(n=len(d), estimate=float(d.mean()), lo=float(np.percentile(bs, 2.5)),
                hi=float(np.percentile(bs, 97.5)), p=p)


def holm(ps):
    order = np.argsort(ps)
    adj = np.empty(len(ps))
    run = 0.0
    for rank, i in enumerate(order):
        run = max(run, min(1.0, (len(ps) - rank) * ps[i]))
        adj[i] = run
    return adj


# --------------------------------------------------------------------------- figures
def style(plt):
    plt.rcParams.update({
        "font.size": 9, "axes.titlesize": 9.5, "axes.labelsize": 9, "axes.edgecolor": TEXT2,
        "axes.labelcolor": TEXT, "xtick.color": TEXT2, "ytick.color": TEXT2,
        "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
        "grid.color": GRID, "grid.linewidth": 0.6, "axes.axisbelow": True,
        "lines.linewidth": 2.0, "lines.markersize": 6, "legend.frameon": False,
        "savefig.dpi": 200, "savefig.bbox": "tight", "font.family": "DejaVu Sans"})


def save(fig, out, name):
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(out, f"{name}.{ext}"))


def errbar(ax, x, m, lo, hi, key, label=None, offset=0.0, line=True):
    x = np.asarray(x, dtype=float) + offset
    m, lo, hi = map(np.asarray, (m, lo, hi))
    yerr = np.vstack([np.nan_to_num(m - lo), np.nan_to_num(hi - m)])
    ax.errorbar(x, m, yerr=yerr, color=COL[key], marker=MRK[key], ms=7, lw=2 if line else 0,
                elinewidth=1.2, capsize=3, label=label, mec="white", mew=1.0,
                ls="-" if line else "none")


def fig1(rows, out, plt, boot, rng):
    fig, axs = plt.subplots(1, 2, figsize=(7.4, 3.0), gridspec_kw={"wspace": 0.35})
    for ax, (y, lab, ylim) in zip(axs, [("n_reached", "true goals reached (of 4)", (1.5, 4.3)),
                                        ("map_rel_2sig", "map 2σ coverage (%)", (0, 105))]):
        for i, loc in enumerate(("truth", "wio")):
            st = [mean_ci([outcome(r, y) for r in rows
                           if r["weather"] == w and r["localization"] == loc], boot, rng)
                  for w in ("dry", "rain")]
            m, lo, hi = zip(*[(s[0], s[1], s[2]) for s in st])
            name = "true pose (oracle)" if loc == "truth" else "own estimate (WIO)"
            errbar(ax, [0, 1], m, lo, hi, loc, name, offset=(i - 0.5) * 0.06)
        if y == "map_rel_2sig":
            ax.axhline(95, color=TEXT2, lw=1, ls=":")
            ax.text(1.32, 95, "95 %\ntarget", color=TEXT2, fontsize=7.5, va="center")
        ax.set_xticks([0, 1], ["dry", "rain"])
        ax.set_xlim(-0.3, 1.3)
        ax.set_ylim(*ylim)
        ax.set_ylabel(lab)
    axs[0].set_title("Goals reached", loc="left", color=TEXT)
    axs[1].set_title("Map 2σ coverage (raw σ)", loc="left", color=TEXT)
    h_, l_ = axs[0].get_legend_handles_labels()
    fig.legend(h_, l_, loc="lower center", ncol=2, bbox_to_anchor=(0.5, -0.08), fontsize=8)
    fig.text(0.0, -0.14, "Planner B1, all scenarios and seeds per cell; mean ± 95 % bootstrap CI.",
             color=TEXT2, fontsize=7.5)
    save(fig, out, "fig1_localisation_weather")
    plt.close(fig)


def pooled_pred(name):
    import pred_eval
    H, E, R = [], [], {"rc": [], "rcq": [], "rq": []}
    for f in sorted(glob.glob(os.path.join(BENCH, name, "runs", "pred_*.csv"))):
        res = pred_eval.evaluate(f, verbose=False)
        if not res:
            continue
        h, e, rc, rcq, rq = res["raw"]
        H.append(h), E.append(e)
        R["rc"].append(rc), R["rcq"].append(rcq), R["rq"].append(rq)
    if not H:
        return None
    H, E = np.concatenate(H), np.concatenate(E)
    R = {k: np.concatenate(v) for k, v in R.items()}
    hs = sorted(set(H))
    tab = {"h": hs, "n": [], "err95": []}
    for k in R:
        tab["cov_" + k], tab["rad_" + k] = [], []
    for h in hs:
        m = H == h
        tab["n"].append(int(m.sum()))
        tab["err95"].append(float(np.percentile(E[m], 95)))
        for k, r in R.items():
            tab["cov_" + k].append(100 * float(np.mean(E[m] <= r[m])))
            tab["rad_" + k].append(float(np.mean(r[m])))
    tab["all"] = {k: (100 * float(np.mean(E <= r)), float(np.mean(r))) for k, r in R.items()}
    return tab


def fig2(tab, out, plt):
    names = {"rc": "Kalman covariance (B2)", "rcq": "covariance + process noise",
             "rq": "online conformal (B3)"}
    fig, axs = plt.subplots(1, 2, figsize=(7.4, 3.0), gridspec_kw={"wspace": 0.3})
    h = tab["h"]
    for k in ("rc", "rcq", "rq"):
        ls = "--" if k == "rcq" else "-"
        axs[0].plot(h, tab["cov_" + k], color=COL[k], marker=MRK[k], ls=ls, ms=6,
                    mec="white" if k != "rcq" else COL[k])
        axs[1].plot(h, tab["rad_" + k], color=COL[k], marker=MRK[k], ls=ls, ms=6,
                    mec="white" if k != "rcq" else COL[k])
        axs[0].lines[-1].set_label(names[k])
    axs[1].plot(h, tab["err95"], color=TEXT2, lw=1.2, ls=":")
    axs[1].lines[-1].set_label("radius needed (true 95 % error)")
    axs[0].axhline(95, color=TEXT2, lw=1, ls=":")
    axs[0].text(1.65, 93.2, "95 % target", color=TEXT2, fontsize=7.5, va="top")
    lo_cov = min(min(tab["cov_" + k]) for k in ("rc", "rcq", "rq"))
    axs[0].set_ylim(max(0, 10 * math.floor((lo_cov - 5) / 10)), 102)
    axs[1].set_yscale("log")
    from matplotlib.ticker import FixedLocator, NullLocator, FuncFormatter
    ticks = [t for t in (0.1, 0.2, 0.5, 1, 2, 5, 10, 20) if
             0.7 * min(min(tab["rad_rq"]), min(tab["err95"])) <= t <= 1.4 * max(tab["rad_rcq"])]
    axs[1].yaxis.set_major_locator(FixedLocator(ticks))
    axs[1].yaxis.set_minor_locator(NullLocator())
    axs[1].yaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}"))
    axs[0].set_ylabel("coverage of true position (%)")
    axs[1].set_ylabel("mean 95 % radius (m)")
    for ax in axs:
        ax.set_xlabel("prediction horizon (s)")
    axs[0].set_title("Coverage of the true agent position", loc="left", color=TEXT)
    axs[1].set_title("Mean 95 % radius (log scale)", loc="left", color=TEXT)
    hs_, ls_ = [], []
    for ax in axs:
        a_, b_ = ax.get_legend_handles_labels()
        hs_ += a_
        ls_ += b_
    fig.legend(hs_, ls_, loc="lower center", ncol=2, bbox_to_anchor=(0.5, -0.16), fontsize=8)
    fig.text(0.0, -0.22, f"{sum(tab['n']):,} predictions over all agent runs, robot-relative; "
             "horizons 0.1-2.5 s.", color=TEXT2, fontsize=7.5)
    save(fig, out, "fig2_prediction_coverage")
    plt.close(fig)


def fig3(rows, out, plt, boot, rng):
    fig, ax = plt.subplots(figsize=(4.2, 2.9))
    for i, (k, col, name) in enumerate((("map_rel_2sig", "raw", "map's own σ"),
                                         ("map_rel_2sig_cal", "cal", "conformally calibrated σ"))):
        ws = [w for w in ("dry", "rain") if any(r.get("weather") == w for r in rows)]
        st = [mean_ci([outcome(r, k) for r in rows if r["weather"] == w], boot, rng)
              for w in ws]
        m, lo, hi = zip(*[(s[0], s[1], s[2]) for s in st])
        errbar(ax, [("dry", "rain").index(w) for w in ws], m, lo, hi, col, name,
               offset=(i - 0.5) * 0.1, line=False)
    ax.axhline(95, color=TEXT2, lw=1, ls=":")
    ax.text(1.32, 95, "95 %\ntarget", color=TEXT2, fontsize=7.5, va="center")
    ax.set_xticks([0, 1], ["dry", "rain"])
    ax.set_xlim(-0.35, 1.3)
    ax.set_ylim(0, 105)
    ax.set_ylabel("map 2σ coverage near robot (%)")
    ax.set_title("Map 2σ coverage: raw vs calibrated", loc="left", color=TEXT)
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, -0.32), ncol=2, fontsize=8)
    fig.text(0.0, -0.2, "Own localisation, all planners and seeds; mean ± 95 % bootstrap CI.",
             color=TEXT2, fontsize=7.5)
    save(fig, out, "fig3_map_calibration")
    plt.close(fig)


def fig4(rows, out, plt, boot, rng):
    scen = sorted({r["scenario"] for r in rows if has_agents(r)})
    if len(scen) > 1:            # one panel per scenario (e.g. enc_dry vs enc_react)
        for sc in scen:
            _fig4(rows, out, plt, boot, rng, sc)
    else:
        _fig4(rows, out, plt, boot, rng, None)


def _fig4(rows, out, plt, boot, rng, scen):
    if scen:
        rows = [r for r in rows if r["scenario"] == scen]
    fig, ax = plt.subplots(figsize=(4.6, 3.1))
    pts = {}
    for pl in PLANNERS:
        t = [num(r, "t_done") for r in rows if r["planner"] == pl
             and timing_run(r) and num(r, "success") == 1]
        ag = [r for r in rows if r["planner"] == pl and has_agents(r)]
        af = [num(r, "contact_atfault") or 0 for r in ag]
        tot = [num(r, "contact_events") or 0 for r in ag]
        if not ag:
            continue
        if not [x for x in t if x is not None]:
            # never reached all goals: no time to place it at; legend entry only
            ax.plot([], [], color=COL[pl], marker=MRK[pl], ms=8, mec="white", lw=0,
                    label=f"{pl}: never reached all goals; {int(sum(tot))} contact(s), "
                          f"{int(sum(af))} at fault ({len(ag)} agent runs)")
            continue
        mt, tlo, thi, n = mean_ci(t, boot, rng)
        ma, alo, ahi, _ = mean_ci(af, boot, rng)
        pts[pl] = (mt, ma)
        ax.errorbar([mt], [ma], xerr=[[np.nan_to_num(mt - tlo)], [np.nan_to_num(thi - mt)]],
                    yerr=[[np.nan_to_num(ma - alo)], [np.nan_to_num(ahi - ma)]], color=COL[pl],
                    marker=MRK[pl], ms=8, mec="white", mew=1, elinewidth=1.2, capsize=3, lw=0,
                    label=f"{pl}: {int(sum(tot))} contact(s), {int(sum(af))} at fault "
                          f"({len(ag)} agent runs)")
    ax.set_xlabel("time to all goals, dry runs with agents (s)")
    ax.set_ylabel("at-fault contacts per agent run")
    ax.set_ylim(bottom=-0.05)
    ax.set_title("Safety vs time" + (f": {scen}" if scen else ""), loc="left", color=TEXT)
    ax.legend(loc="upper left", bbox_to_anchor=(0.0, -0.17), fontsize=7.5, borderaxespad=0)
    fig.text(0.0, -0.42, "At fault: robot moving towards the agent (> 0.1 m/s) at contact.\n"
             "Time over runs that reached all goals; mean ± 95 % bootstrap CI.",
             color=TEXT2, fontsize=7.5)
    save(fig, out, "fig4_safety_vs_time" + (f"_{scen}" if scen else ""))
    plt.close(fig)


def fig5(rows, out, plt, rng):
    import matplotlib.patheffects as pe
    pref = ["nav_dry", "nav_agents_dry", "nav_rain", "nav_agents_rain"]
    present = sorted({r["scenario"] for r in rows})
    scen = [x for x in pref if x in present] + [x for x in present if x not in pref]
    ng = max(int(num(r, "n_goals") or 4) for r in rows)
    fig, axs = plt.subplots(1, len(scen), figsize=(1.9 * len(scen) + 0.6, 2.4), sharey=True,
                            squeeze=False)
    axs = axs[0]
    present = [p_ for p_ in PLANNERS if any(r["planner"] == p_ for r in rows)]
    for ax, sc in zip(axs, scen):
        for i, pl in enumerate(present):
            v = [num(r, "n_reached") for r in rows if r["planner"] == pl and r["scenario"] == sc]
            v = [x for x in v if x is not None]
            if not v:
                continue
            jit = rng.uniform(-0.12, 0.12, len(v))
            ax.scatter(np.full(len(v), i) + jit, v, s=18, color=COL[pl], marker=MRK[pl],
                       alpha=0.75, edgecolors="white", linewidths=0.5)
            ax.plot([i - 0.3, i + 0.3], [np.mean(v)] * 2, color=TEXT, lw=2, solid_capstyle="butt",
                    path_effects=[pe.Stroke(linewidth=4, foreground="white"), pe.Normal()])
        ax.set_xticks(range(len(present)), present)
        ax.set_xlim(-0.6, len(present) - 0.4)
        ax.set_title(sc.replace("nav_", "").replace("_", " + ") if sc.startswith("nav_")
                     else sc, color=TEXT)
        ax.set_ylim(-0.3, ng + 0.3)
        ax.grid(axis="x", visible=False)
    axs[0].set_ylabel(f"true goals reached (of {ng})")
    fig.text(0.0, -0.06, "Each dot one run (own localisation); bar = mean.",
             color=TEXT2, fontsize=7.5)
    save(fig, out, "fig5_goals_by_planner")
    plt.close(fig)


DISRUPT = [("disrupt_slow_s", "agent-seconds lost to slowing"),
           ("disrupt_deflect_m", "avoidance forced on agents (m)"),
           ("disrupt_dev_ms", "path deviation (m x s)"),
           ("disrupt_intrude_s", "personal-space time (s)")]


def has_disrupt(rows):
    return any(num(r, "disrupt_slow_s") is not None for r in rows)


def fig6(rows, out, plt, rng):
    """Disruption of the agents by the robot, per planner (one panel per metric, scenarios as
    hollow = agents ignore the robot / filled = reactive agents)."""
    import matplotlib.patheffects as pe
    rows = [r for r in rows if has_agents(r) and num(r, "disrupt_slow_s") is not None]
    if not rows:
        return
    present = [p_ for p_ in PLANNERS if any(r["planner"] == p_ for r in rows)]
    scen = sorted({r["scenario"] for r in rows})
    fig, axs = plt.subplots(1, len(DISRUPT), figsize=(2.3 * len(DISRUPT) + 0.6, 2.6),
                            squeeze=False)
    axs = axs[0]
    w = 0.38 if len(scen) > 1 else 0.0
    for ax, (k, lab) in zip(axs, DISRUPT):
        for i, pl in enumerate(present):
            for j, sc in enumerate(scen):
                v = [num(r, k) for r in rows if r["planner"] == pl and r["scenario"] == sc]
                v = [x for x in v if x is not None]
                if not v:
                    continue
                x0 = i + (j - (len(scen) - 1) / 2) * w
                jit = rng.uniform(-0.08, 0.08, len(v))
                filled = "react" in sc or len(scen) == 1
                ax.scatter(np.full(len(v), x0) + jit, v, s=16, marker=MRK[pl],
                           color=COL[pl] if filled else "white", edgecolors=COL[pl],
                           linewidths=0.9, alpha=0.8)
                ax.plot([x0 - 0.15, x0 + 0.15], [np.mean(v)] * 2, color=TEXT, lw=2,
                        solid_capstyle="butt",
                        path_effects=[pe.Stroke(linewidth=4, foreground="white"), pe.Normal()])
        ax.set_xticks(range(len(present)), present)
        ax.set_xlim(-0.7, len(present) - 0.3)
        ax.set_title(lab, color=TEXT, fontsize=9)
        ax.grid(axis="x", visible=False)
        ax.set_ylim(bottom=0)
    note = "Each dot one run; bar = mean. Totals per run (whole mission)."
    if len(scen) > 1:
        note += "  Left / hollow: " + scen[0] + ";  right / filled: " + scen[1] + "."
    fig.text(0.0, -0.08, note, color=TEXT2, fontsize=7.5)
    save(fig, out, "fig6_disruption")
    plt.close(fig)


# --------------------------------------------------------------------------- report
def planner_section(pl, md, prow, a, rng, scen):
    """Summary table and paired comparisons for one set of planner-study runs."""
    md += ["| planner | goals | full | at-fault contacts / agent run | contacts / agent run | "
           "time, dry with agents (s) | relaxed steps |", "| --- | --- | --- | --- | --- | --- | --- |"]
    for pn in PLANNERS:
        c = [r for r in pl if r["planner"] == pn]
        if not c:
            continue
        ag = [r for r in c if has_agents(r)]
        rs = [num(r, "relax_share") for r in c]
        rs = [x for x in rs if x is not None]
        rx = f"{np.mean(rs):.0f} %" if rs and pn == "B4" else "-"
        g = mean_ci([outcome(r, "n_reached") for r in c], a.boot, rng)
        s = mean_ci([outcome(r, "success") for r in c], a.boot, rng)
        af = mean_ci([num(r, "contact_atfault") or 0 for r in ag], a.boot, rng)
        ce = mean_ci([num(r, "contact_events") or 0 for r in ag], a.boot, rng)
        t = mean_ci([num(r, "t_done") for r in c if timing_run(r)
                     and num(r, "success") == 1], a.boot, rng)
        md.append(f"| {pn} | {fmt(g[0])} [{fmt(g[1])}, {fmt(g[2])}] | {fmt(100 * s[0], 0)} % | "
                  f"{fmt(af[0])} [{fmt(af[1])}, {fmt(af[2])}] | {fmt(ce[0])} | "
                  f"{fmt(t[0], 0)} [{fmt(t[1], 0)}, {fmt(t[2], 0)}] (n={t[3]}) | {rx} |")
    md.append("")
    if has_disrupt(pl):
        md += ["Disruption of the agents by the robot (per agent run, whole mission; "
               "disruption.py):", "",
               "| planner | agent-seconds lost to slowing | avoidance forced (m) | "
               "path deviation (m x s) | max deviation (m) | personal-space time (s) |",
               "| --- | --- | --- | --- | --- | --- |"]
        for pn in PLANNERS:
            c = [r for r in pl if r["planner"] == pn and has_agents(r)
                 and num(r, "disrupt_slow_s") is not None]
            if not c:
                continue
            cells = []
            for k in ("disrupt_slow_s", "disrupt_deflect_m", "disrupt_dev_ms", "disrupt_dev_max",
                      "disrupt_intrude_s"):
                v_ = [num(r, k) for r in c]
                v_ = [x for x in v_ if x is not None]
                if not v_:
                    cells.append("-")
                    continue
                m_ = mean_ci(v_, a.boot, rng)
                cells.append(f"{fmt(m_[0])} [{fmt(m_[1])}, {fmt(m_[2])}]")
            md.append(f"| {pn} | " + " | ".join(cells) + " |")
        md.append("")
    present = [p_ for p_ in PLANNERS if any(r["planner"] == p_ for r in pl)]
    pairs = [(x, "B1") for x in present if x != "B1" and "B1" in present]
    pairs += [(x, b) for x, b in (("B3", "B2"), ("B3L", "B2"), ("B3L", "B3"), ("B4", "B3L"),
                                  ("B4", "B3"), ("B4", "B2")) if x in present and b in present]
    outcomes = [("n_reached", "goals reached", None),
                ("contact_atfault", "at-fault contacts per run",
                 has_agents),
                ("contact_events", "contact events per run", has_agents),
                ("clearance", "min clearance to agents (m)", has_agents),
                ("t_done", "time to all goals (s)", lambda r: num(r, "success") == 1)]
    for k, lab in DISRUPT:
        if has_disrupt(pl):
            outcomes.append((k, lab + " per run",
                             lambda r, k=k: has_agents(r) and num(r, k) is not None))
    for y, lab, flt in outcomes:
        res = [(x, b, paired(pl, x, b, y, flt, a.boot, rng)) for x, b in pairs]
        res = [t for t in res if t[2]]
        if not res:
            continue
        adj = holm(np.array([t[2]["p"] for t in res]))
        md += [f"**{lab}** (difference = first - second)", "",
               "| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |",
               "| --- | --- | --- | --- | --- | --- |"]
        for (x, b, r_), ph in zip(res, adj):
            md.append(f"| {x} - {b} | {r_['n']} | {fmt(r_['estimate'])} | [{fmt(r_['lo'])}, "
                      f"{fmt(r_['hi'])}] | {fmt(r_['p'], 3)} | {fmt(ph, 3)} |")
            prow.append(dict(scenario=scen, outcome=y, comparison=f"{x}-{b}", p_holm=ph, **r_))
        md.append("")


def fmt(x, d=2):
    return "-" if x is None or not np.isfinite(x) else f"{x:.{d}f}"


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--loc", default="b1", help="localisation-study benchmark")
    p.add_argument("--plan", default="b2", help="planner-study benchmark")
    p.add_argument("--boot", type=int, default=5000)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--out", default="", help="output folder under bench/ (default: analysis, "
                   "or analysis_<plan> when --plan is not b2)")
    a = p.parse_args()
    rng = np.random.default_rng(a.seed)
    out = os.path.join(BENCH, a.out or ("analysis" if a.plan == "b2" else f"analysis_{a.plan}"))
    os.makedirs(out, exist_ok=True)
    md = ["# DUPE-Sim analysis", "",
          f"Localisation study: `{a.loc}` (planner B1). Planner study: `{a.plan}` "
          "(own localisation, paired by scenario x seed). 95 % bootstrap CIs "
          f"({a.boot} resamples); p: bootstrap (factorial) or sign-flip permutation (paired), "
          "Holm-corrected within each outcome for the planner comparisons. For rare counts "
          "(contacts) the bootstrap CI is unreliable when few pairs differ: judge those by the "
          "permutation p and the raw counts.", ""]

    # ---- localisation study
    loc = [r for r in load(a.loc) if r["planner"] == "B1"]
    md += ["## Localisation study (factorial: weather x localisation x agents)", "",
           f"{len(loc)} runs.", ""]
    md += ["| cell | n | goals /4 | full success | drift % | map 2sig % |",
           "| --- | --- | --- | --- | --- | --- |"]
    for w in ("dry", "rain"):
        for lc in ("truth", "wio"):
            c = [r for r in loc if r["weather"] == w and r["localization"] == lc]
            if not c:
                continue
            g = mean_ci([outcome(r, "n_reached") for r in c], a.boot, rng)
            s = mean_ci([outcome(r, "success") for r in c], a.boot, rng)
            d = mean_ci([outcome(r, "drift_pct") for r in c], a.boot, rng)
            m = mean_ci([outcome(r, "map_rel_2sig") for r in c], a.boot, rng)
            md.append(f"| {w}, {lc} | {len(c)} | {fmt(g[0])} [{fmt(g[1])}, {fmt(g[2])}] | "
                      f"{fmt(100 * s[0], 0)} % | {fmt(d[0], 1)} [{fmt(d[1], 1)}, {fmt(d[2], 1)}] | "
                      f"{fmt(m[0], 0)} [{fmt(m[1], 0)}, {fmt(m[2], 0)}] |")
    md.append("")
    eff_rows = []
    for y, lab in (("n_reached", "goals reached"), ("success", "full success (0/1)"),
                   ("drift_pct", "drift %"), ("map_rel_2sig", "map 2sig %")):
        res = factorial(loc, y, a.boot, rng)
        if not res:
            continue
        md += [f"**{lab}**", "", "| effect | estimate | 95 % CI | p (bootstrap) |",
               "| --- | --- | --- | --- |"]
        for e in res:
            md.append(f"| {e['effect']} | {fmt(e['estimate'])} | [{fmt(e['lo'])}, {fmt(e['hi'])}] "
                      f"| {fmt(e['p_boot'], 3)} |")
            eff_rows.append(dict(outcome=y, **e))
        md.append("")
    with open(os.path.join(out, "effects_localisation.csv"), "w", newline="") as f:
        w_ = csv.DictWriter(f, fieldnames=["outcome", "effect", "estimate", "lo", "hi", "p_boot"])
        w_.writeheader()
        w_.writerows(eff_rows)

    # ---- planner study
    pl = [r for r in load(a.plan) if r["localization"] == "wio"]
    md += ["## Planner study (paired by scenario x seed)", "", f"{len(pl)} runs.", ""]
    scen = sorted({r["scenario"] for r in pl})
    prow = []
    if len(scen) > 1:
        # different conditions (e.g. non-reactive vs reactive agents): each scenario on its own,
        # each its own Holm family
        for sc in scen:
            md += [f"### {sc}", ""]
            planner_section([r for r in pl if r["scenario"] == sc], md, prow, a, rng, sc)
    else:
        planner_section(pl, md, prow, a, rng, scen[0] if scen else "")
    with open(os.path.join(out, "effects_planners.csv"), "w", newline="") as f:
        w_ = csv.DictWriter(f, fieldnames=["scenario", "outcome", "comparison", "n", "estimate",
                                           "lo", "hi", "p", "p_holm"])
        w_.writeheader()
        w_.writerows(prow)

    # calibration (planner study runs: every run has the new perception logs)
    md += ["## Calibration", ""]
    tab = pooled_pred(a.plan)
    if tab:
        md += [f"Agent prediction radii vs true positions (robot-relative), "
               f"{sum(tab['n']):,} predictions:", "",
               "| horizon (s) | covariance | cov. + process noise | conformal | radius cov / "
               "cov+q / conf (m) | true 95 % error (m) |", "| --- | --- | --- | --- | --- | --- |"]
        for i, h in enumerate(tab["h"]):
            md.append(f"| {h:.1f} | {tab['cov_rc'][i]:.0f} % | {tab['cov_rcq'][i]:.0f} % | "
                      f"{tab['cov_rq'][i]:.0f} % | {tab['rad_rc'][i]:.2f} / {tab['rad_rcq'][i]:.2f} "
                      f"/ {tab['rad_rq'][i]:.2f} | {tab['err95'][i]:.2f} |")
        al = tab["all"]
        md += [f"| all | {al['rc'][0]:.0f} % | {al['rcq'][0]:.0f} % | {al['rq'][0]:.0f} % | "
               f"{al['rc'][1]:.2f} / {al['rcq'][1]:.2f} / {al['rq'][1]:.2f} | |", ""]
    md += ["| weather | map 2sig raw | map 2sig calibrated | gain (paired) |",
           "| --- | --- | --- | --- |"]
    for w in ("dry", "rain"):
        c = [r for r in pl if r["weather"] == w]
        rw = mean_ci([outcome(r, "map_rel_2sig") for r in c], a.boot, rng)
        cl = mean_ci([outcome(r, "map_rel_2sig_cal") for r in c], a.boot, rng)
        gn = mean_ci([outcome(r, "cal_gain") for r in c], a.boot, rng)
        md.append(f"| {w} | {fmt(rw[0], 0)} [{fmt(rw[1], 0)}, {fmt(rw[2], 0)}] % | "
                  f"{fmt(cl[0], 0)} [{fmt(cl[1], 0)}, {fmt(cl[2], 0)}] % | "
                  f"+{fmt(gn[0], 1)} [{fmt(gn[1], 1)}, {fmt(gn[2], 1)}] |")
    md.append("")

    # ---- figures
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        style(plt)
        fig1(loc, out, plt, a.boot, rng)
        if tab:
            fig2(tab, out, plt)
        fig3(pl, out, plt, a.boot, rng)
        fig4(pl, out, plt, a.boot, rng)
        fig5(pl, out, plt, rng)
        fig6(pl, out, plt, rng)
        md += ["## Figures", ""] + [f"![{os.path.splitext(f)[0]}]({f})" for f in
                                     sorted(os.listdir(out)) if f.startswith("fig") and
                                     f.endswith(".png")]
    except ImportError:
        md += ["(matplotlib not installed: `sudo apt install python3-matplotlib` for figures)"]
    with open(os.path.join(out, "report.md"), "w") as f:
        f.write("\n".join(md) + "\n")
    print("\n".join(md))
    print(f"\nwrote {out}/report.md, effects_*.csv and figures")


if __name__ == "__main__":
    main()
