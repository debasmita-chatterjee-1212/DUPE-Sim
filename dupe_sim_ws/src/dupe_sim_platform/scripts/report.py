#!/usr/bin/env python3
"""Expected-error report for a mission (platform M3): one self-contained HTML file.

From the N runs of a mission (results.csv of the benchmark mission_<name>) it states what to
expect from the NEXT run of the same mission:

  - for each error measure, a bound that a new run stays within with 95 % probability.
    Distribution-free: if the N runs and the next one are exchangeable (same mission,
    independent random seeds), the probability that the new value exceeds the k-th smallest
    of the N observed values is at most 1 - k / (N + 1). So the ceil(0.95 (N + 1))-th
    smallest value is a 95 % bound; it exists from N = 19 runs on. This is split conformal
    prediction with no model, the same idea the robot uses for its agent predictions.
  - for success (all goals / the whole path), the observed rate with a 95 % Wilson interval
  - for contacts (rare counts), the rate per run with an exact 95 % upper limit (Poisson);
    zero contacts in N runs still allows up to ~3 / N per run

  ros2 run dupe_sim_platform dupe_sim.py report my_mission.yaml
"""
import base64
import csv
import html
import math
import os
import time

CONF = 0.95
BLUE, INK, INK2, RULE, BAD = "#257de0", "#1f1f1f", "#5c5c5c", "#e3e3e3", "#c0392b"


# --- statistics ------------------------------------------------------------------------------------
def f(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def upper_bound(vals, conf=CONF):
    """Distribution-free (conformal) upper bound for a new run; None if too few runs."""
    v = sorted(x for x in vals if x is not None)
    n = len(v)
    k = math.ceil(conf * (n + 1))
    return v[k - 1] if 1 <= k <= n else None


def lower_bound(vals, conf=CONF):
    v = sorted((x for x in vals if x is not None), reverse=True)
    n = len(v)
    k = math.ceil(conf * (n + 1))
    return v[k - 1] if 1 <= k <= n else None


def median(vals):
    v = sorted(x for x in vals if x is not None)
    if not v:
        return None
    m = len(v) // 2
    return v[m] if len(v) % 2 else 0.5 * (v[m - 1] + v[m])


def wilson(k, n, z=1.96):
    if n == 0:
        return (None, None)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def poisson_upper(k, conf=CONF):
    """Exact one-sided upper limit of a Poisson mean from k observed events."""
    def cdf(k_, lam):                   # P(X <= k_)
        return sum(math.exp(-lam + i * math.log(lam) - math.lgamma(i + 1))
                   for i in range(k_ + 1)) if lam > 0 else 1.0
    lo, hi = 0.0, max(10.0, 3.0 * (k + 3))
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if cdf(k, mid) > 1 - conf:
            lo = mid
        else:
            hi = mid
    return hi


# --- drawing ---------------------------------------------------------------------------------------
def fmt(v, unit, nd=2):
    if v is None:
        return "–"
    if unit == "%":
        return f"{v:.0f} %"
    if unit == "s":
        return f"{v:.0f} s"
    if unit == "cm":
        return f"{100 * v:.1f} cm"
    return f"{v:.{nd}f} {unit}".strip()


def bt(v, unit):
    """A bound in running text: bold value, or a plain note when there are too few runs."""
    return f"<b>{fmt(v, unit)}</b>" if v is not None else "<i>(needs 19+ runs for a bound)</i>"


def big_bound(v, unit):
    return (fmt(v, unit) + " <small>95 % bound</small>" if v is not None
            else "– <small>needs 19+ runs for a 95 % bound</small>")


def strip_svg(vals, ids, bound, unit, lower=False, worst=None):
    """One-row dot strip: each run a dot (hover = run and value), the 95 % bound a line."""
    pts = [(v, i) for v, i in zip(vals, ids) if v is not None]
    if not pts:
        return ""
    W, H, pad = 460, 54, 14
    lo = min(v for v, _ in pts + [(bound, "")] if v is not None)
    hi = max(v for v, _ in pts + [(bound, "")] if v is not None)
    if hi - lo < 1e-9:
        lo, hi = lo - 1, hi + 1
    dlo, dhi = min(v for v, _ in pts), max(v for v, _ in pts)      # labels: the data
    span = hi - lo
    lo, hi = lo - 0.06 * span, hi + 0.06 * span

    def X(v):
        return pad + (v - lo) / (hi - lo) * (W - 2 * pad)

    out = [f'<svg viewBox="0 0 {W} {H}" width="100%" role="img" '
           f'aria-label="values of the {len(pts)} runs">',
           f'<line x1="{pad}" x2="{W - pad}" y1="30" y2="30" stroke="{RULE}" stroke-width="1"/>']
    seen = {}
    for v, rid in sorted(pts):
        key = round(X(v) / 7)
        dy = min(seen.get(key, 0), 4)          # stack at most 2 above / 2 below the axis
        seen[key] = seen.get(key, 0) + 1
        y = 30 - 5 * ((dy + 1) // 2) * (1 if dy % 2 else -1)
        col = BAD if rid == worst else BLUE
        out.append(f'<circle cx="{X(v):.1f}" cy="{y:.1f}" r="4.5" fill="{col}" '
                   f'stroke="white" stroke-width="1.5"><title>{html.escape(str(rid))}: '
                   f'{fmt(v, unit)}</title></circle>')
    if bound is not None:
        x = X(bound)
        out.append(f'<line x1="{x:.1f}" x2="{x:.1f}" y1="8" y2="46" stroke="{INK}" '
                   f'stroke-width="2" stroke-dasharray="4 3"/>')
        anchor = "end" if x > W * 0.7 else "start"
        dx = -5 if anchor == "end" else 5
        out.append(f'<text x="{x + dx:.1f}" y="10" font-size="10.5" fill="{INK}" '
                   f'text-anchor="{anchor}">95 % bound {fmt(bound, unit)}</text>')
    out.append(f'<text x="{X(dlo):.1f}" y="{H - 1}" font-size="10" fill="{INK2}" '
               f'text-anchor="middle">{fmt(dlo, unit)}</text>')
    if X(dhi) - X(dlo) > 60:
        out.append(f'<text x="{X(dhi):.1f}" y="{H - 1}" font-size="10" fill="{INK2}" '
                   f'text-anchor="middle">{fmt(dhi, unit)}</text>')
    out.append("</svg>")
    return "".join(out)


# --- report ----------------------------------------------------------------------------------------
def build(mission, rows, preview_png, out_path, replay_html="", replay_css=""):
    """mission: resolved mission dict; rows: results.csv rows of its runs."""
    ok = [r for r in rows if str(r.get("status", "")).startswith("ok")]
    n = len(ok)
    ids = [r["run_id"].rsplit("_s", 1)[-1] for r in ok]
    ids = [f"run {i}" for i in ids]
    path = mission["mission"]["kind"] == "path"
    agents = mission["agents"]["pedestrians"] + mission["agents"]["vehicles"] + \
        len(mission["agents"]["extra"])
    reactive = agents and mission["agents"]["behaviour"] == "reactive"
    get = lambda k: [f(r.get(k)) for r in ok]          # noqa: E731

    succ = [f(r.get("success")) == 1 for r in ok]
    k = sum(succ)
    lo_s, hi_s = wilson(k, n)
    cards, sentences = [], []

    def card(title, value, sub, svg="", tone=""):
        cards.append(f'<section class="card {tone}"><h3>{html.escape(title)}</h3>'
                     f'<div class="big">{value}</div><p>{sub}</p>{svg}</section>')

    # 1 completion
    what = "the whole path" if path else "all goals"
    card("Mission completed",
         f"{k} of {n} runs",
         f"{what.capitalize()} in {100 * k / n:.0f} % of runs; the true rate is between "
         f"{100 * lo_s:.0f} % and {100 * hi_s:.0f} % (95 % confidence)." if n else "no runs")
    sentences.append(f"The robot completed {what} in <b>{k} of {n}</b> runs "
                     f"(true rate {100 * lo_s:.0f}–{100 * hi_s:.0f} %).")

    # 2 time
    tt = [f(r.get("t_done")) if s else None for r, s in zip(ok, succ)]
    tb = upper_bound(tt)
    if any(x is not None for x in tt):
        card("Time to complete", fmt(median(tt), "s") + " <small>typical</small>",
             (f"When it completes, 95 % of runs finish within {bt(tb, 's')}"
              if tb is not None else
              f"Only {sum(x is not None for x in tt)} runs completed: too few for a 95 % "
              "bound on the time")
             + f"; time limit {mission['mission']['time_limit']:g} s.",
             strip_svg(tt, ids, tb, "s"))

    # 3 path deviation / position error
    if path:
        xm = get("path_xte_max")
        b = upper_bound(xm)
        worst = ids[xm.index(max(x for x in xm if x is not None))] if any(xm) else None
        card("Distance from the path", big_bound(b, "m"),
             f"The largest distance from the path in a run: typically "
             f"{fmt(median(xm), 'm')}; a new run stays within {bt(b, 'm')} with 95 % "
             f"probability. Average over a run: {fmt(median(get('path_xte_mean')), 'm')}.",
             strip_svg(xm, ids, b, "m", worst=worst))
        sentences.append(f"It stays within {bt(b, 'm')} of the path (95 % of runs)."
                         if b is not None else
                         f"Its largest distance from the path is typically "
                         f"<b>{fmt(median(xm), 'm')}</b> (a 95 % bound needs 19+ runs).")
    else:
        rd = get("route_dev_max")
        if any(x is not None for x in rd):
            b = upper_bound(rd)
            vals = [x for x in rd if x is not None]
            worst = ids[rd.index(max(vals))]
            card("Detour from the route", big_bound(b, "m"),
                 f"How far the robot strays from the straight line between goals (largest in a "
                 f"run), mostly while making way for people or vehicles: typically "
                 f"{fmt(median(rd), 'm')}, within {bt(b, 'm')} in 95 % of runs. Average over a "
                 f"run: {fmt(median(get('route_dev_mean')), 'm')}. Plan at least this much free "
                 f"space beside the route.",
                 strip_svg(rd, ids, b, "m", worst=worst))
            sentences.append(f"It strays at most {bt(b, 'm')} from the straight route between "
                             "goals (95 % of runs)." if b is not None else
                             f"Its largest detour from the straight route is typically "
                             f"<b>{fmt(median(rd), 'm')}</b> (a 95 % bound needs 19+ runs).")
    pe = get("pose_err_max")
    b = upper_bound(pe)
    card("Robot's own position error", big_bound(b, "m"),
         f"How far the robot's estimate of where it is drifts from the truth (largest in a "
         f"run): typically {fmt(median(pe), 'm')}, within {bt(b, 'm')} in 95 % of runs.",
         strip_svg(pe, ids, b, "m"))
    sentences.append(f"Its own position estimate is off by at most {bt(b, 'm')} "
                     "(95 % of runs)." if b is not None else
                     f"Its own position estimate is typically off by up to "
                     f"<b>{fmt(median(pe), 'm')}</b> (a 95 % bound needs 19+ runs).")

    # 4 map
    me = get("map_rel_rmse")
    b = upper_bound(me)
    card("Terrain map error", big_bound(b, "cm"),
         f"Height error of the map the robot builds (RMS over the mapped area): typically "
         f"{fmt(median(me), 'cm')}, within {bt(b, 'cm')} in 95 % of runs.",
         strip_svg(me, ids, b, "cm"))

    # 5 safety
    if agents:
        ce = [int(x) for x in get("contact_events") if x is not None]
        cf = [int(x) for x in get("contact_atfault") if x is not None]
        tot, fault = sum(ce), sum(cf)
        up = poisson_upper(fault) / max(1, len(cf))
        runs_c = sum(1 for x in ce if x > 0)
        cl = get("clearance")
        lb = lower_bound(cl)
        tone = "warn" if fault else ""
        card("Contacts with people or vehicles",
             f"{tot} <small>in {n} runs</small>",
             f"{runs_c} run(s) had a contact; {fault} were caused by the robot (it was moving "
             f"into the agent). Robot-caused contacts per run: at most <b>{up:.2f}</b> "
             f"(95 % upper limit). Closest approach: 95 % of runs keep at least "
             f"{bt(lb, 'm')} (negative = overlap).",
             strip_svg(cl, ids, lb, "m", lower=True), tone)
        sentences.append(f"Robot-caused contacts: <b>{fault}</b> in {n} runs "
                         f"(at most {up:.2f} per run, 95 % limit).")
        if reactive:
            sl, de = get("disrupt_slow_s"), get("disrupt_deflect_m")
            if any(x is not None for x in sl):
                card("Disruption to people",
                     f"{fmt(median(de), 'm')} <small>typical avoidance</small>",
                     f"How much people had to give way: per run they stepped aside or slowed "
                     f"by {fmt(median(de), 'm')} in total (95 % bound "
                     f"{bt(upper_bound(de), 'm')}) and lost "
                     f"{fmt(median(sl), 's')} of walking time (95 % bound "
                     f"{bt(upper_bound(sl), 's')}).",
                     strip_svg(de, ids, upper_bound(de), "m"))

    # table
    cols = [("run", None), ("completed", "success"), ("time", "t_done")]
    if not path:
        cols.append(("goals", "n_reached"))
    if path:
        cols += [("path dev. max", "path_xte_max"), ("path covered", "path_done_pct")]
    cols += [("position err.", "pose_err_max"), ("map err.", "map_rel_rmse")]
    if agents:
        cols += [("contacts (robot)", None), ("closest", "clearance")]
    units = {"t_done": "s", "path_xte_max": "m", "path_done_pct": "%", "pose_err_max": "m",
             "map_rel_rmse": "cm", "clearance": "m"}
    trs = []
    for r, rid in sorted(zip(ok, ids), key=lambda z: int(z[1].split()[-1])):
        tds = []
        for lab, key in cols:
            if lab == "run":
                tds.append(rid)
            elif lab == "completed":
                tds.append("yes" if f(r.get("success")) == 1 else "no")
            elif lab == "goals":
                tds.append(f"{int(f(r.get('n_reached')) or 0)}/{int(f(r.get('n_goals')) or 0)}")
            elif lab == "contacts (robot)":
                tds.append(f"{int(f(r.get('contact_events')) or 0)} "
                           f"({int(f(r.get('contact_atfault')) or 0)})")
            else:
                tds.append(fmt(f(r.get(key)), units.get(key, "")))
        trs.append("<tr>" + "".join(f"<td>{html.escape(t)}</td>" for t in tds) + "</tr>")
    table = ("<table><thead><tr>" + "".join(f"<th>{html.escape(c)}</th>" for c, _ in cols)
             + "</tr></thead><tbody>" + "".join(trs) + "</tbody></table>")

    img = ""
    if preview_png and os.path.exists(preview_png):
        with open(preview_png, "rb") as fh:
            img = ('<img class="preview" alt="top-down view of the mission" src="data:image/png;'
                   'base64,' + base64.b64encode(fh.read()).decode() + '">')
    few = "" if n >= 19 else (f'<p class="note">Only {n} runs: a 95 % bound needs at least 19. '
                              "Bounds marked – are missing; run more with "
                              "<code>dupe_sim run ... --runs 20</code>.</p>")
    t, w, ev = mission["terrain"], mission["weather"], mission["evaluate"]
    desc = (f"{t['size']:g} m {t['shape']} terrain ({t['surface']}"
            + (", " + ", ".join(p["surface"] for p in t["patches"]) + " patches"
               if t["patches"] else "") + "), "
            + ("rain from " + f"{w['rain']['start']:g} s" if w["rain"] else "dry") + ", "
            + (f"{mission['agents']['pedestrians']} pedestrians and "
               f"{mission['agents']['vehicles']} vehicles "
               f"({'reacting to' if reactive else 'ignoring'} the robot)" if agents
               else "no agents")
            + f"; planner {ev['planner']}, {ev['localization']} localisation.")
    doc = f"""<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{html.escape(mission['name'])}: what to expect</title>
<style>
:root {{ --ink:{INK}; --ink2:{INK2}; --rule:{RULE}; }}
body {{ font: 15px/1.5 system-ui, -apple-system, "Segoe UI", sans-serif; color: var(--ink);
       margin: 0; background: #fafafa; }}
main {{ max-width: 1020px; margin: 0 auto; padding: 32px 24px 60px; }}
h1 {{ font-size: 26px; margin: 0 0 4px; }} h2 {{ font-size: 18px; margin: 36px 0 12px; }}
.sub {{ color: var(--ink2); margin: 0 0 20px; }}
.top {{ display: grid; grid-template-columns: 1fr 1fr; gap: 24px; align-items: start; }}
.preview {{ width: 100%; border: 1px solid var(--rule); border-radius: 8px; background: white; }}
.short {{ background: white; border: 1px solid var(--rule); border-radius: 8px; padding: 16px 20px; }}
.short li {{ margin: 6px 0; }}
.cards {{ display: grid; grid-template-columns: repeat(auto-fill, minmax(300px, 1fr)); gap: 14px; }}
.card {{ background: white; border: 1px solid var(--rule); border-radius: 8px; padding: 14px 16px; }}
.card.warn {{ border-left: 4px solid {BAD}; }}
.card h3 {{ font-size: 13px; text-transform: uppercase; letter-spacing: .04em; color: var(--ink2);
           margin: 0 0 4px; }}
.big {{ font-size: 26px; font-weight: 600; }} .big small {{ font-size: 13px; color: var(--ink2);
       font-weight: 400; }}
.card p {{ margin: 6px 0 4px; font-size: 13.5px; color: #333; }}
table {{ border-collapse: collapse; width: 100%; background: white; font-size: 13px; }}
th, td {{ padding: 6px 10px; border-bottom: 1px solid var(--rule); text-align: right; }}
th:first-child, td:first-child {{ text-align: left; }}
thead th {{ position: sticky; top: 0; background: #f2f2f2; font-weight: 600; }}
.tablewrap {{ max-height: 460px; overflow: auto; border: 1px solid var(--rule); border-radius: 8px; }}
.note {{ background: #fff6e5; border: 1px solid #f0d9a8; border-radius: 6px; padding: 8px 12px; }}
.method {{ font-size: 13.5px; color: #333; }}
code {{ background: #f0f0f0; padding: 1px 4px; border-radius: 3px; }}
{replay_css}
@media (max-width: 760px) {{ .top {{ grid-template-columns: 1fr; }} }}
</style></head><body><main>
<h1>{html.escape(mission['name'])}: what to expect</h1>
<p class="sub">{html.escape(desc)} {n} simulated runs, {time.strftime('%d %b %Y')}.</p>
{few}
<div class="top">{img}<div class="short"><h2 style="margin-top:0">In short</h2><ul>
{''.join(f'<li>{s}</li>' for s in sentences)}</ul>
<p class="method">"95 % bound" = a new run of this mission stays within it with 95 %
probability. Each dot in the charts below is one run; hover for its value.</p></div></div>
<h2>Details</h2><div class="cards">{''.join(cards)}</div>
{('<h2>Watch a run</h2><p class="method">Top-down replay from the logs: the truth and, '
   'at the same time, what the robot believes. The worst run is selected first.</p>'
   + replay_html) if replay_html else ''}
<h2>Every run</h2><div class="tablewrap">{table}</div>
<h2>How the numbers are made</h2>
<div class="method"><p><b>Bounds.</b> The runs differ only in their random seeds (sensor
noise, agent speeds and paths, planner sampling), so they and a future run are exchangeable.
For N runs, the ⌈0.95·(N+1)⌉-th smallest observed value is then exceeded by a new run with
probability at most 5 %, whatever the distribution of the errors (split conformal prediction;
needs N ≥ 19). Success rates use a 95 % Wilson interval; contact rates an exact 95 % Poisson
upper limit.</p>
<p><b>Limits.</b> These are simulation results for this mission's terrain, weather, agents,
robot and planner; they carry over to a real robot only as far as the simulator matches it.
Agents follow simple behaviour models. Position and path errors are measured against the
simulator's ground truth.</p></div>
</main></body></html>"""
    with open(out_path, "w") as fh:
        fh.write(doc)
    return out_path


def load_rows(results_csv):
    with open(results_csv) as fh:
        return list(csv.DictReader(fh))
