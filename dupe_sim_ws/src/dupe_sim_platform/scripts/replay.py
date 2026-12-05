#!/usr/bin/env python3
"""Replays of mission runs (platform M4): a top-down animation of a run, from its logs.

Shows the truth AND the robot's belief at once:
  - the true robot (black box) and where the robot thinks it is (orange outline)
  - the true agents (blue pedestrians, red vehicles)
  - what the robot's tracker sees: each tracked agent (blue ring) and its predicted position
    1 s ahead with the calibrated (conformal) 95 % zone around it (orange disc)
  - the planner's current plan (green line; runs after week 14 log it)
  - the path or goals, the agents' area, the robot's trail
with play / pause, speed, a time slider, and (in the report) a run selector.

load_run() extracts a run from the logs (downsampled to 5 frames per second); page() /
player_html() make the player (self-contained HTML + canvas, no internet needed);
video() renders the same view to MP4 (ffmpeg) or GIF (no ffmpeg).
"""
import base64
import io
import json
import math
import os
import shutil
import warnings

import numpy as np

warnings.filterwarnings("ignore", message="Some errors were detected")
FPS = 5.0


def _csv(path, **kw):
    if not os.path.exists(path):
        return None
    d = np.genfromtxt(path, delimiter=",", names=True, invalid_raise=False, **kw)
    return d if d.size > 1 else None


def load_run(runs_dir, rid, fps=FPS):
    """One run's replay data (dict, JSON-ready), or None if its logs are missing."""
    nav = _csv(os.path.join(runs_dir, f"nav_{rid}.csv"))
    gt = _csv(os.path.join(runs_dir, f"run_{rid}.csv"))
    if nav is None or gt is None:
        return None
    nav = nav[np.isfinite(nav["t"])]
    gt = gt[np.isfinite(gt["t"]) & np.isfinite(gt["gt_x"])]
    t0, t1 = float(nav["t"][0]), float(nav["t"][-1])
    T = np.arange(t0, t1 + 1e-9, 1.0 / fps)

    def interp(tt, t, v, angle=False):
        return np.interp(tt, t, np.unwrap(v) if angle else v)

    def nearest(t, tt):
        i = np.clip(np.searchsorted(t, tt), 1, len(t) - 1)
        return np.where(np.abs(t[i - 1] - tt) < np.abs(t[i] - tt), i - 1, i)

    r2 = lambda a: [round(float(x), 2) for x in a]            # noqa: E731
    out = {"rid": rid, "t": r2(T - t0),
           "true": [r2(interp(T, gt["t"], gt["gt_x"])), r2(interp(T, gt["t"], gt["gt_y"])),
                    r2(interp(T, gt["t"], gt["gt_yaw"], True))],
           "est": [r2(interp(T, nav["t"], nav["x"])), r2(interp(T, nav["t"], nav["y"])),
                   r2(interp(T, nav["t"], nav["yaw"], True))]}
    j = nearest(nav["t"], T)
    out["v"] = r2(nav["v"][j])
    out["rho"] = r2(nav["rho"][j]) if "rho" in nav.dtype.names else [0.0] * len(T)
    done = ~np.isfinite(nav["gx"])
    out["t_done"] = round(float(nav["t"][done][0] - t0), 1) if done.any() else None

    ag = _csv(os.path.join(runs_dir, f"agents_{rid}.csv"), dtype=None, encoding=None)
    out["agents"] = []
    if ag is not None:
        for name in sorted(set(ag["agent"])):
            a = ag[(ag["agent"] == name) & np.isfinite(ag["t"])]
            if len(a) < 2:
                continue
            out["agents"].append({"name": str(name), "veh": str(a["type"][0]) == "vehicle",
                                  "x": r2(interp(T, a["t"], a["x"])),
                                  "y": r2(interp(T, a["t"], a["y"])),
                                  "yaw": r2(interp(T, a["t"], a["heading"], True))})

    pr = _csv(os.path.join(runs_dir, f"pred_{rid}.csv"))
    out["tracks"] = [[] for _ in T]
    if pr is not None:
        pr = pr[np.abs(pr["h"] - 1.0) < 1e-6]            # the 1 s horizon
        if len(pr) > 1:
            ut = np.unique(pr["t"])
            for k, i in enumerate(nearest(ut, T)):
                if abs(ut[i] - T[k]) > 0.3:
                    continue
                for row in pr[pr["t"] == ut[i]]:
                    out["tracks"][k].append(
                        [round(float(row["x"]), 2), round(float(row["y"]), 2),
                         round(float(row["x"] + row["vx"]), 2),
                         round(float(row["y"] + row["vy"]), 2), round(float(row["rq"]), 2)])

    pl = _csv(os.path.join(runs_dir, f"plan_{rid}.csv"))
    out["plan"] = None
    if pl is not None:
        jp = nearest(pl["t"], T)
        out["plan"] = [[round(float(pl[f"{c}{i}"][k]), 2) for i in range(10) for c in "xy"]
                       for k in jp]
    return out


# --- background --------------------------------------------------------------------------------
def view_box(sc, margin=3.0):
    """Region to show: the route, the agents' area and the start, plus a margin (square)."""
    pts = [[0.0, 0.0]] + list(sc.get("goals") or [])
    A = sc.get("agent_bounds")
    if sc.get("agents") and A:
        pts += [[-A, -A], [A, A]]
    P = np.array(pts, float)
    lo, hi = P.min(0) - margin, P.max(0) + margin
    c, h = (lo + hi) / 2, max(hi - lo) / 2
    half = sc["terrain_shape"]["size_xy"] / 2
    h = min(h, half)
    c = np.clip(c, -half + h, half - h)
    return [float(c[0] - h), float(c[0] + h), float(c[1] - h), float(c[1] + h)]


SURF_COL = {"gravel": (0.55, 0.55, 0.55), "grass": (0.25, 0.61, 0.25), "mud": (0.48, 0.29, 0.13)}


def background_png(sc, grid, box, px=700):
    """Hillshade + surfaces of the view box, as PNG bytes (no annotations)."""
    from matplotlib.colors import LightSource
    from PIL import Image
    x0, x1, y0, y1 = box
    xs, ys = np.linspace(x0, x1, px), np.linspace(y0, y1, px)
    X, Y = np.meshgrid(xs, ys)
    H = grid.height(X.ravel(), Y.ravel()).reshape(px, px)
    sh = LightSource(azdeg=315, altdeg=45).hillshade(H, vert_exag=2.0, dx=xs[1] - xs[0],
                                                       dy=ys[1] - ys[0])
    t = sc["terrain"]
    cls = np.full(H.shape, t["base_class"], dtype=object)
    for reg in t.get("regions", []):
        if reg["shape"] == "circle":
            m = np.hypot(X - reg["center"][0], Y - reg["center"][1]) <= reg["radius"]
        elif reg["shape"] == "rect":
            m = ((X >= reg["min"][0]) & (X <= reg["max"][0]) &
                 (Y >= reg["min"][1]) & (Y <= reg["max"][1]))
        else:
            continue
        cls[m] = reg["class"]
    rgb = np.zeros(H.shape + (3,))
    for name, col in SURF_COL.items():
        m = cls == name
        rgb[m] = col
    light = 0.55 + 0.45 * sh[..., None]               # shade
    img = np.clip(0.62 * (1 - 0.35) + 0.35 * rgb, 0, 1) * light
    img = 0.5 * img + 0.5 * 0.97                      # wash out: the background stays quiet
    img = (np.flipud(np.clip(img, 0, 1)) * 255).astype(np.uint8)
    buf = io.BytesIO()
    Image.fromarray(img).save(buf, format="PNG", optimize=True)
    return buf.getvalue()


# --- player ------------------------------------------------------------------------------------
PLAYER_JS = r"""
(function(){
const R = window.REPLAY;
const cv = document.getElementById('rp-canvas'), ctx = cv.getContext('2d');
const sel = document.getElementById('rp-run'), sl = document.getElementById('rp-slider');
const btn = document.getElementById('rp-play'), spd = document.getElementById('rp-speed');
const hud = document.getElementById('rp-hud');
const show = {belief: document.getElementById('rp-belief'), plan: document.getElementById('rp-plan'),
              trail: document.getElementById('rp-trail')};
const bg = new Image(); bg.src = R.bg;
const [X0, X1, Y0, Y1] = R.box;
let run = null, k = 0, playing = false, last = null, acc = 0;
function fit(){ const w = Math.min(cv.parentElement.clientWidth, 720);
  const dpr = window.devicePixelRatio || 1; cv.style.width = w + 'px'; cv.style.height = w + 'px';
  cv.width = w * dpr; cv.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); draw(); }
const S = () => parseFloat(cv.style.width) / (X1 - X0);
const P = (x, y) => [(x - X0) * S(), (Y1 - y) * S()];
function box(x, y, yaw, L, W, fill, stroke, lw){ const [px, py] = P(x, y), s = S();
  ctx.save(); ctx.translate(px, py); ctx.rotate(-yaw); ctx.beginPath();
  ctx.rect(-L / 2 * s, -W / 2 * s, L * s, W * s); if (fill){ ctx.fillStyle = fill; ctx.fill(); }
  if (stroke){ ctx.strokeStyle = stroke; ctx.lineWidth = lw || 2; ctx.stroke(); }
  ctx.beginPath(); ctx.moveTo(L / 2 * s, 0); ctx.lineTo(L / 2 * s - 0.18 * s, -0.12 * s);
  ctx.lineTo(L / 2 * s - 0.18 * s, 0.12 * s); ctx.closePath();
  ctx.fillStyle = stroke || '#fff'; if (fill) ctx.fillStyle = '#fff'; ctx.fill(); ctx.restore(); }
function circle(x, y, r, fill, stroke, lw, dash){ const [px, py] = P(x, y);
  ctx.beginPath(); ctx.arc(px, py, Math.max(1, r * S()), 0, 2 * Math.PI);
  if (fill){ ctx.fillStyle = fill; ctx.fill(); }
  if (stroke){ ctx.setLineDash(dash || []); ctx.strokeStyle = stroke; ctx.lineWidth = lw || 1.5;
    ctx.stroke(); ctx.setLineDash([]); } }
function line(pts, col, lw, dash){ ctx.beginPath(); pts.forEach((q, i) => { const [px, py] = P(q[0], q[1]);
  i ? ctx.lineTo(px, py) : ctx.moveTo(px, py); }); ctx.strokeStyle = col; ctx.lineWidth = lw;
  ctx.setLineDash(dash || []); ctx.stroke(); ctx.setLineDash([]); }
function draw(){
  if (!run) return; const w = parseFloat(cv.style.width);
  ctx.clearRect(0, 0, w, w); if (bg.complete) ctx.drawImage(bg, 0, 0, w, w);
  if (R.area){ const a = R.area; line([[-a,-a],[a,-a],[a,a],[-a,a],[-a,-a]], '#8a8a8a', 1, [5, 4]); }
  const route = [[0, 0]].concat(R.points);
  if (R.kind === 'path') line(route, 'rgba(244,114,48,.75)', 3);
  else { line(route, 'rgba(244,114,48,.7)', 1.5, [2, 4]);
    R.points.forEach((g, i) => { circle(g[0], g[1], 0.45, '#f47230', '#fff', 1.5);
      const [px, py] = P(g[0], g[1]); ctx.fillStyle = '#fff'; ctx.font = 'bold 11px system-ui';
      ctx.textAlign = 'center'; ctx.textBaseline = 'middle'; ctx.fillText(i + 1, px, py); }); }
  if (show.trail.checked){ const tr = []; for (let i = 0; i <= k; i++) tr.push([run.true[0][i], run.true[1][i]]);
    line(tr, 'rgba(25,25,25,.35)', 1.5); }
  if (show.belief.checked) (run.tracks[k] || []).forEach(q => {
    circle(q[2], q[3], q[4], 'rgba(244,114,48,.13)', 'rgba(244,114,48,.55)', 1);
    line([[q[0], q[1]], [q[2], q[3]]], 'rgba(244,114,48,.7)', 1);
    circle(q[0], q[1], 0.38, null, '#257de0', 2); });
  run.agents.forEach(a => { if (a.veh) box(a.x[k], a.y[k], a.yaw[k], 1.0, 0.6, '#c0392b', null);
    else circle(a.x[k], a.y[k], 0.25, '#257de0', '#fff', 1.2); });
  if (show.plan.checked && run.plan){ const p = run.plan[k], pts = [];
    for (let i = 0; i < 10; i++) pts.push([p[2 * i], p[2 * i + 1]]); line(pts, '#00b894', 2.5); }
  box(run.true[0][k], run.true[1][k], run.true[2][k], 0.6, 0.55, '#191919', null);
  box(run.est[0][k], run.est[1][k], run.est[2][k], 0.6, 0.55, null, '#f47230', 2);
  const err = Math.hypot(run.est[0][k] - run.true[0][k], run.est[1][k] - run.true[1][k]);
  hud.innerHTML = `<b>t ${run.t[k].toFixed(1)} s</b> &nbsp; speed ${run.v[k].toFixed(2)} m/s &nbsp; ` +
    `own position error ${err.toFixed(2)} m &nbsp; ` +
    (run.rho[k] > 0 ? `<span class="rp-relax">margins relaxed ${(100 * run.rho[k]).toFixed(0)} %</span>` : '') +
    (run.t_done !== null && run.t[k] >= run.t_done ? ' &nbsp; <b>finished</b>' : '');
  sl.value = k; }
function load(i){ run = R.runs[i]; k = 0; sl.max = run.t.length - 1; draw(); }
function step(ts){ if (!playing){ last = null; return; } if (last !== null){
    acc += (ts - last) / 1000 * parseFloat(spd.value) * R.fps;
    while (acc >= 1){ acc -= 1; if (k < run.t.length - 1) k++; else { playing = false; btn.textContent = '▶ play'; } } }
  last = ts; draw(); requestAnimationFrame(step); }
btn.onclick = () => { playing = !playing; btn.textContent = playing ? '❚❚ pause' : '▶ play';
  if (playing){ if (k >= run.t.length - 1) k = 0; requestAnimationFrame(step); } };
sl.oninput = () => { k = parseInt(sl.value); draw(); };
Object.values(show).forEach(c => c.onchange = draw);
if (sel){ R.runs.forEach((r, i) => { const o = document.createElement('option'); o.value = i;
  o.textContent = r.label || r.rid; sel.appendChild(o); });
  sel.value = R.start || 0; sel.onchange = () => load(parseInt(sel.value)); }
bg.onload = draw; window.addEventListener('resize', fit); load(R.start || 0); fit();
})();
"""

PLAYER_CSS = """
.rp { background: white; border: 1px solid #e3e3e3; border-radius: 8px; padding: 14px 16px; }
.rp-bar { display: flex; flex-wrap: wrap; gap: 10px 16px; align-items: center; margin-bottom: 8px;
          font-size: 13.5px; }
.rp-bar button { font: inherit; padding: 4px 12px; border: 1px solid #bbb; border-radius: 6px;
                 background: #f6f6f6; cursor: pointer; min-width: 84px; }
.rp-bar select { font: inherit; padding: 3px 6px; }
#rp-slider { width: 100%; margin: 8px 0 4px; }
#rp-hud { font-size: 13px; color: #333; min-height: 20px; }
.rp-relax { color: #b35400; }
.rp-legend { display: flex; flex-wrap: wrap; gap: 4px 16px; font-size: 12.5px; color: #444;
             margin-top: 8px; }
.rp-legend i { display: inline-block; width: 14px; height: 10px; margin-right: 5px;
               vertical-align: -1px; }
"""


def player_html(runs, sc, bg_png, box, start=0):
    """HTML fragment (div + script) for a replay player over one or more runs."""
    mi = sc.get("mission") or {"kind": "goals", "points": sc.get("goals", [])}
    data = {"runs": runs, "start": start, "box": box, "fps": FPS,
            "bg": "data:image/png;base64," + base64.b64encode(bg_png).decode(),
            "kind": mi.get("kind", "goals"), "points": mi.get("points") or sc.get("goals", []),
            "area": sc.get("agent_bounds") if sc.get("agents") else None}
    has_plan = any(r.get("plan") for r in runs)
    sel = ('<label>run <select id="rp-run"></select></label>' if len(runs) > 1 else "")
    legend = ('<div class="rp-legend">'
              '<span><i style="background:#191919"></i>robot (true)</span>'
              '<span><i style="border:2px solid #f47230;background:none"></i>robot (its own '
              'estimate)</span>'
              '<span><i style="background:#257de0;border-radius:50%"></i>pedestrian</span>'
              '<span><i style="background:#c0392b"></i>vehicle</span>'
              '<span><i style="border:2px solid #257de0;border-radius:50%;background:none"></i>'
              'agent as the robot tracks it</span>'
              '<span><i style="background:rgba(244,114,48,.25);border-radius:50%"></i>its '
              'predicted position in 1 s, 95 % zone</span>'
              + ('<span><i style="background:#00b894;height:3px"></i>the robot\'s plan</span>'
                 if has_plan else "") + '</div>')
    return (f'<div class="rp"><div class="rp-bar">{sel}'
            '<button id="rp-play">▶ play</button>'
            '<label>speed <select id="rp-speed"><option value="1">1×</option>'
            '<option value="2">2×</option><option value="4" selected>4×</option>'
            '<option value="8">8×</option></select></label>'
            '<label><input type="checkbox" id="rp-belief" checked> what the robot sees</label>'
            f'<label{" hidden" if not has_plan else ""}><input type="checkbox" id="rp-plan" '
            f'{"checked" if has_plan else ""}> its plan</label>'
            '<label><input type="checkbox" id="rp-trail" checked> trail</label></div>'
            '<canvas id="rp-canvas"></canvas><input type="range" id="rp-slider" min="0" value="0">'
            f'<div id="rp-hud"></div>{legend}</div>'
            f'<script>window.REPLAY = {json.dumps(data, separators=(",", ":"))};</script>'
            f'<script>{PLAYER_JS}</script>')


def page(title, fragment):
    return f"""<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>{title}</title>
<style>body {{ font: 15px/1.5 system-ui, -apple-system, "Segoe UI", sans-serif; color: #1f1f1f;
margin: 0; background: #fafafa; }} main {{ max-width: 780px; margin: 0 auto; padding: 24px; }}
h1 {{ font-size: 22px; margin: 0 0 12px; }} {PLAYER_CSS}</style></head>
<body><main><h1>{title}</h1>{fragment}</main></body></html>"""


# --- video -------------------------------------------------------------------------------------
def video(run, sc, bg_png, box, out, speed=4.0):
    """Render a run to MP4 (needs ffmpeg) or GIF. Returns the path written."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import animation
    from matplotlib.patches import Circle, Polygon
    from PIL import Image

    x0, x1, y0, y1 = box
    fig, ax = plt.subplots(figsize=(6.4, 6.8))
    ax.imshow(Image.open(io.BytesIO(bg_png)), extent=[x0, x1, y0, y1], origin="upper")
    mi = sc.get("mission") or {"kind": "goals", "points": sc.get("goals", [])}
    pts = np.array([[0.0, 0.0]] + list(mi.get("points") or sc.get("goals", [])))
    ax.plot(pts[:, 0], pts[:, 1], color="#f47230", lw=2.5 if mi.get("kind") == "path" else 1.2,
            alpha=0.8, ls="-" if mi.get("kind") == "path" else ":")
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])

    def rect(x, y, yaw, L, W):
        c, s = math.cos(yaw), math.sin(yaw)
        return [(x + c * a - s * b, y + s * a + c * b)
                for a, b in ((L / 2, W / 2), (-L / 2, W / 2), (-L / 2, -W / 2), (L / 2, -W / 2))]

    trail, = ax.plot([], [], color="#191919", alpha=0.35, lw=1.4)
    plan, = ax.plot([], [], color="#00b894", lw=2.2)
    true_p = Polygon(rect(0, 0, 0, 0.6, 0.55), closed=True, fc="#191919", zorder=6)
    est_p = Polygon(rect(0, 0, 0, 0.6, 0.55), closed=True, fill=False, ec="#f47230", lw=2,
                    zorder=7)
    ax.add_patch(true_p)
    ax.add_patch(est_p)
    agents = []
    for a in run["agents"]:
        p = (Polygon(rect(0, 0, 0, 1.0, 0.6), closed=True, fc="#c0392b", zorder=5) if a["veh"]
             else Circle((0, 0), 0.25, fc="#257de0", ec="white", lw=1, zorder=5))
        ax.add_patch(p)
        agents.append(p)
    zones = []
    hud = ax.set_title("", loc="left", fontsize=10)
    fig.text(0.02, 0.015, "black: robot (true)   orange outline: robot's own estimate   blue: "
             "pedestrians   red: vehicles\norange discs: predicted positions in 1 s (95 % zones)"
             + ("   green: the robot's plan" if run.get("plan") else ""), fontsize=7.5,
             color="#444444")
    fig.subplots_adjust(left=0.02, right=0.98, top=0.94, bottom=0.07)

    def frame(k):
        for z in zones:
            z.remove()
        zones.clear()
        trail.set_data(run["true"][0][:k + 1], run["true"][1][:k + 1])
        true_p.set_xy(rect(run["true"][0][k], run["true"][1][k], run["true"][2][k], 0.6, 0.55))
        est_p.set_xy(rect(run["est"][0][k], run["est"][1][k], run["est"][2][k], 0.6, 0.55))
        for p, a in zip(agents, run["agents"]):
            if a["veh"]:
                p.set_xy(rect(a["x"][k], a["y"][k], a["yaw"][k], 1.0, 0.6))
            else:
                p.center = (a["x"][k], a["y"][k])
        for q in run["tracks"][k]:
            z = Circle((q[2], q[3]), q[4], fc=(0.96, 0.45, 0.19, 0.13), ec=(0.96, 0.45, 0.19, 0.5),
                       lw=0.8, zorder=3)
            ax.add_patch(z)
            zones.append(z)
        if run.get("plan"):
            p = run["plan"][k]
            plan.set_data(p[0::2], p[1::2])
        hud.set_text(f"{run['rid']}   t {run['t'][k]:.1f} s   speed {run['v'][k]:.2f} m/s"
                     + (f"   margins relaxed {100 * run['rho'][k]:.0f} %" if run["rho"][k] > 0
                        else ""))
        return []

    n = len(run["t"])
    fps_out = FPS * speed
    ani = animation.FuncAnimation(fig, frame, frames=n, blit=False)
    if shutil.which("ffmpeg") and out.endswith(".mp4"):
        ani.save(out, writer=animation.FFMpegWriter(fps=fps_out, bitrate=1800), dpi=110)
    else:
        out = os.path.splitext(out)[0] + ".gif"
        ani.save(out, writer=animation.PillowWriter(fps=min(fps_out, 20)), dpi=70)
    plt.close(fig)
    return out
