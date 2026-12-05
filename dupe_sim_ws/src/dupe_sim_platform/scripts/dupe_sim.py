#!/usr/bin/env python3
"""dupe_sim: describe a mission in one file, check it, see it, run it.

  dupe_sim new my_mission                 write a commented mission file to start from
  dupe_sim examples                       list the example missions (copy one with 'new')
  dupe_sim check my_mission.yaml          check it; explains every problem it finds
  dupe_sim build my_mission.yaml          build it + a top-down preview picture
  dupe_sim run my_mission.yaml --view     one run with the 3D window open (+ --belief: a
                                          second window with what the robot believes)
  dupe_sim run my_mission.yaml            evaluate.runs runs, headless (resumable), then
                                          the expected-error report (report.html)
  dupe_sim report my_mission.yaml         (re)write the report from the runs so far
  dupe_sim replay my_mission.yaml --run 7 replay run 7 (top-down, truth + robot's belief);
                                          --video also renders an MP4
  dupe_sim presets                        terrain shapes, surfaces, planners

(Installed as: ros2 run dupe_sim_platform dupe_sim.py ...; add
 alias dupe_sim="ros2 run dupe_sim_platform dupe_sim.py" to ~/.bashrc for the short form.)

Built files go to ~/dupe_sim_logs/missions/<name>/: the scenario and benchmark the simulator
uses, the resolved mission (all defaults filled in) and preview.png. Multi-run results go to
~/dupe_sim_logs/bench/mission_<name>/ (benchmark runner).
"""
import argparse
import math
import os
import shutil
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mission as M  # noqa: E402


def where(path):
    """How to open a written file: in Docker, its place in the host's ./dupe_sim_logs or the
    mission folder; natively, the WSL path plus the explorer.exe command."""
    if os.environ.get("DUPE_SIM_IN_DOCKER"):
        logs = os.path.expanduser("~/dupe_sim_logs")
        if path.startswith(logs):
            return f"./dupe_sim_logs{path[len(logs):]}  (in the folder you ran docker/dupe_sim from)"
        if path.startswith("/missions"):
            return f".{path[len('/missions'):]}"
        return path
    return f"{path}\n  open it from Windows:  explorer.exe \"$(wslpath -w {path})\""


def gazebo_lib():
    try:
        from ament_index_python.packages import get_package_prefix
        p = os.path.join(get_package_prefix("dupe_sim_gazebo"), "lib", "dupe_sim_gazebo")
    except Exception:            # source tree (tests)
        p = os.path.join(HERE, "..", "..", "dupe_sim_gazebo", "scripts")
    if p not in sys.path:
        sys.path.insert(0, p)


def share_dir():
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory("dupe_sim_platform")
    except Exception:
        return os.path.join(HERE, "..")


CALIB = ("heightmap_mapping.yaml", "tracker_calib.yaml")


def ensure_calib():
    """Copy the shipped default calibration files to ~/.dupe_sim/ when they are missing
    (a fresh install); never overwrite a file the user calibrated."""
    home = os.path.expanduser("~/.dupe_sim")
    src = os.path.join(share_dir(), "config")
    for name in CALIB:
        dst = os.path.join(home, name)
        if os.path.exists(dst):
            continue
        if not os.path.exists(os.path.join(src, name)):
            print(f"  ! {dst} is missing and no default is installed; see "
                  "dupe_sim_platform/config/README.md")
            continue
        os.makedirs(home, exist_ok=True)
        shutil.copy(os.path.join(src, name), dst)
        if not os.environ.get("DUPE_SIM_IN_DOCKER"):   # every Docker command is a fresh container
            print(f"  first run: installed the default {name} in {home}/")


# --- terrain ---------------------------------------------------------------------------------------
def height_grid(sc):
    """Generate (if missing) and load the mission terrain's height grid; same file the
    simulator and the evaluators use."""
    gazebo_lib()
    from gen_heightmap import make_heightmap
    from make_terrain_world import write_height_grid
    from terrain_model import HeightGrid
    s = sc["terrain_shape"]
    xy, z, r = float(s["size_xy"]), float(s["size_z"]), float(s["roughness"])
    tag = f"{s['px']}_s{s['seed']}" + ("" if (xy, z, r) == (64.0, 3.0, 0.5)
                                       else f"_x{xy:g}_z{z:g}_r{r:g}")
    path = os.path.expanduser(f"~/.dupe_sim/height_{tag}.bin")
    if not os.path.exists(path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        write_height_grid(path, make_heightmap(int(s["px"]), int(s["seed"]), r, xy, M.PAD),
                          xy, z)
    return HeightGrid(path)


def slope_warnings(sc, grid):
    """Steepest slope along each straight leg of the route (the planner may detour, but a
    goal on a steep slope stays hard)."""
    W = []
    pts = [[0.0, 0.0]] + sc["goals"]
    for i, (a, b) in enumerate(zip(pts[:-1], pts[1:])):
        n = max(2, int(math.dist(a, b) / 0.25))
        x, y = np.linspace(a[0], b[0], n), np.linspace(a[1], b[1], n)
        nrm = grid.normal(x, y)
        deg = np.degrees(np.arccos(np.clip(nrm[:, 2], -1, 1)))
        if deg.max() > 20:
            W.append(f"route leg {i + 1} ({a} -> {b}) crosses slopes up to {deg.max():.0f} deg; "
                     "expect slipping or detours")
    for i, g in enumerate(sc["goals"]):
        d = float(np.degrees(np.arccos(grid.normal(np.array([g[0]]), np.array([g[1]]))[0, 2])))
        if d > 15:
            W.append(f"goal {i + 1} {g} sits on a {d:.0f} deg slope")
    return W


# --- preview ---------------------------------------------------------------------------------------
SURF_COL = {"gravel": "#8c8c8c", "grass": "#3f9b3f", "mud": "#7a4a22"}
INK, INK2 = "#1f1f1f", "#5c5c5c"


def preview(sc, grid, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LightSource
    from matplotlib.lines import Line2D
    from matplotlib.patches import Circle, Patch, Rectangle

    import replay
    x0, x1, y0, y1 = replay.view_box(sc, margin=5.0)    # the mission area, not all terrain
    half = sc["terrain_shape"]["size_xy"] / 2
    n = 400
    xs, ys = np.linspace(x0, x1, n), np.linspace(y0, y1, n)
    X, Y = np.meshgrid(xs, ys)
    H = grid.height(X.ravel(), Y.ravel()).reshape(n, n)
    fig, ax = plt.subplots(figsize=(7.2, 6.4))
    shade = LightSource(azdeg=315, altdeg=45).hillshade(H, vert_exag=2.0,
                                                         dx=xs[1] - xs[0], dy=ys[1] - ys[0])
    ax.imshow(shade, cmap="gray", origin="lower", extent=[x0, x1, y0, y1],
              vmin=-0.2, vmax=1.3)
    lv = np.linspace(H.min(), H.max(), 8)[1:-1]
    if H.max() - H.min() > 0.3:
        ax.contour(X, Y, H, levels=lv, colors="white", linewidths=0.5, alpha=0.6)

    # surfaces
    t = sc["terrain"]
    base = t["base_class"]
    ax.add_patch(Rectangle((-half, -half), 2 * half, 2 * half, color=SURF_COL[base],
                           alpha=0.25, lw=0))
    for reg in t.get("regions", []):
        c = SURF_COL.get(reg["class"], "#999999")
        if reg["shape"] == "circle":
            ax.add_patch(Circle(reg["center"], reg["radius"], color=c, alpha=0.45, lw=0))
        elif reg["shape"] == "rect":
            (ra, rb), (rc, rd) = reg["min"], reg["max"]
            ax.add_patch(Rectangle((ra, rb), rc - ra, rd - rb, color=c, alpha=0.45, lw=0))
    handles = [Patch(color=SURF_COL[s], alpha=0.6, label=s) for s in SURF_COL
               if s in t["classes"]]

    # agents
    agents = sc.get("agents") or []
    if agents:
        A = sc.get("agent_bounds", half)
        ax.add_patch(Rectangle((-A, -A), 2 * A, 2 * A, fill=False, ls="--", lw=1.0, ec=INK2))
        for ag in agents:
            veh = ag.get("type") == "vehicle"
            col = "#c0392b" if veh else "#1f5fbf"
            if ag.get("motion") == "waypoints":
                w = np.array(ag["waypoints"] + ([ag["waypoints"][0]] if len(ag["waypoints"]) > 2
                                                else []))
                ax.plot(w[:, 0], w[:, 1], color=col, lw=1.6 if veh else 1.1,
                        ls="-" if veh else (0, (4, 2)), alpha=0.85)
                ax.annotate("", xy=w[1], xytext=w[0] + 0.35 * (w[1] - w[0]),
                            arrowprops=dict(arrowstyle="->", color=col, lw=1.2))
            elif ag.get("motion") == "random_walk":
                ax.plot(*ag["start"], marker="o", ms=6, color=col, mec="white", mew=0.8)
            elif "start" in ag:
                ax.plot(*ag["start"], marker="s", ms=6, color=col, mec="white", mew=0.8)
        kinds = {(ag.get("type") == "vehicle", ag.get("motion")) for ag in agents}
        if (False, "waypoints") in kinds:
            handles.append(Line2D([], [], color="#1f5fbf", lw=1.1, ls=(0, (4, 2)),
                                  label="pedestrian route"))
        if (False, "random_walk") in kinds:
            handles.append(Line2D([], [], color="#1f5fbf", marker="o", lw=0, mec="white",
                                  label="wandering pedestrian (start)"))
        if any(v for v, _ in kinds):
            handles.append(Line2D([], [], color="#c0392b", lw=1.6, label="vehicle route"))
        handles.append(Line2D([], [], color=INK2, ls="--", lw=1.0, label="agent area"))

    # route
    pts = np.array([[0.0, 0.0]] + sc["goals"])
    path = (sc.get("mission") or {}).get("kind") == "path"
    ax.plot(pts[:, 0], pts[:, 1], color="#f47230", lw=2.6 if path else 1.4,
            ls="-" if path else (0, (1, 1.5)), zorder=5)
    if path:
        # direction arrows mid-segment; vertices as small dots (start/end can coincide)
        for a_, b_ in zip(pts[:-1], pts[1:]):
            if np.hypot(*(b_ - a_)) > 1.0:
                m_ = a_ + 0.55 * (b_ - a_)
                ax.annotate("", xy=m_, xytext=a_ + 0.45 * (b_ - a_), zorder=6,
                            arrowprops=dict(arrowstyle="-|>", color="#f47230", lw=0,
                                            mutation_scale=16))
        ax.plot(pts[1:, 0], pts[1:, 1], "o", ms=5, color="#f47230", mec="white", mew=1.0,
                zorder=6)
    else:
        for i, g in enumerate(sc["goals"]):
            ax.plot(*g, marker="o", ms=15, color="#f47230", mec="white", mew=1.5, zorder=6)
            ax.text(g[0], g[1], str(i + 1), ha="center", va="center", color="white",
                    fontsize=8, fontweight="bold", zorder=7)
    ax.plot(0, 0, marker=(3, 0, -90), ms=13, color=INK, mec="white", mew=1.2, zorder=7)
    handles += [Line2D([], [], color=INK, marker=(3, 0, -90), lw=0, ms=10, label="robot start"),
                Line2D([], [], color="#f47230", marker="o", lw=2.6 if path else 1.4,
                       ms=5 if path else 8, ls="-" if path else (0, (1, 1.5)), mec="white",
                       label="path to follow" if path else "goals, in order")]

    rain = [e for e in t.get("events", []) if e.get("type") == "rain"]
    sub = (f"mission area of a {2 * half:g} m terrain; relief here "
           f"{H.max() - H.min():.1f} m; "
           + (f"rain from {rain[0]['t_start']:g} s" if rain else "dry")
           + f"; time limit {sc['duration']:g} s")
    ax.set_title(f"{sc['name']}", loc="left", color=INK, fontsize=12, pad=18)
    ax.text(0, 1.012, sub, transform=ax.transAxes, color=INK2, fontsize=8.5)
    ax.set_xlabel("x (m, east)", color=INK2)
    ax.set_ylabel("y (m, north)", color=INK2)
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect("equal")
    ax.tick_params(colors=INK2, labelsize=8)
    for s in ax.spines.values():
        s.set_color("#bbbbbb")
    ax.legend(handles=handles, loc="upper left", bbox_to_anchor=(1.01, 1.0), frameon=False,
              fontsize=8)
    fig.tight_layout()
    fig.savefig(out, dpi=130, bbox_inches="tight")
    plt.close(fig)


# --- commands --------------------------------------------------------------------------------------
def examples_dir():
    return os.path.join(share_dir(), "missions")


def cmd_new(a):
    src = os.path.join(examples_dir(), (a.example or "template") + ".yaml")
    if not os.path.exists(src):
        sys.exit(f"no example '{a.example}'; see: dupe_sim examples")
    dst = a.name if a.name.endswith(".yaml") else a.name + ".yaml"
    if os.path.exists(dst):
        sys.exit(f"{dst} exists; pick another name")
    txt = open(src).read()
    stem = os.path.splitext(os.path.basename(dst))[0]
    lines = [f"name: {stem}" if ln.startswith("name:") else ln for ln in txt.splitlines()]
    with open(dst, "w") as f:
        f.write("\n".join(lines) + "\n")
    print(f"wrote {dst}  (from {os.path.basename(src)}); edit it, then: dupe_sim check {dst}")


def cmd_examples(_):
    d = examples_dir()
    for fn in sorted(os.listdir(d)):
        if fn.endswith(".yaml"):
            first = open(os.path.join(d, fn)).readline().strip("# \n")
            print(f"  {fn[:-5]:18s} {first}")
    print("\ncopy one:  dupe_sim new my_mission --example <name>")


def cmd_presets(_):
    print("terrain.shape")
    for k, v in M.SHAPES.items():
        print(f"  {k:8s} {v['about']}")
    print("terrain.surface / patches")
    for k, v in M.SURFACES.items():
        print(f"  {k:8s} wheel slip compliance dry {v['dry'][0]:g} / wet {v['wet'][0]:g}, "
              f"rolling resistance {v['rr'][0]:g}")
    print("evaluate.planner")
    for k, v in M.PLANNERS.items():
        print(f"  {k:8s} {v['about']}")
    print("agents.behaviour\n  reactive      pedestrians step aside / stop, vehicles brake"
          "\n  ignore_robot  agents keep their course (worst case)")


def _report_errors(e):
    print(f"\n{len(e.errors)} problem(s):")
    for x in e.errors:
        print(f"  x {x}")
    for x in e.warnings:
        print(f"  ! {x}")


def cmd_check(a):
    try:
        r, W = M.check(M.load(a.file))
    except M.MissionError as e:
        _report_errors(e)
        sys.exit(1)
    print(M.describe(r))
    for x in W:
        print(f"  ! {x}")
    print("\nOK" + (f" ({len(W)} warning(s))" if W else ""))
    return r


def do_build(path, quiet=False):
    try:
        r, sp, bp, W = M.build(path)
    except M.MissionError as e:
        _report_errors(e)
        sys.exit(1)
    import yaml
    with open(sp) as f:
        sc = yaml.safe_load(f)
    grid = height_grid(sc)
    W += slope_warnings(sc, grid)
    d = os.path.dirname(sp)
    pv = os.path.join(d, "preview.png")
    preview(sc, grid, pv)
    if not quiet:
        print(M.describe(r))
        for x in W:
            print(f"  ! {x}")
        print(f"\nbuilt -> {d}/\n  {os.path.basename(sp):24s} scenario (simulator input)"
              f"\n  {'benchmark.yaml':24s} {r['evaluate']['runs']} runs (benchmark runner)"
              f"\n  {'preview.png':24s} top-down picture of the mission")
    return r, sp, bp


def cmd_build(a):
    do_build(a.file)
    print("\nnext:  dupe_sim run", a.file, "--view    (watch one run)")


def cmd_run(a):
    r, sp, bp = do_build(a.file, quiet=True)
    print(M.describe(r))
    if a.view:
        d = os.path.join(M.mission_dir(r), "view")
        os.makedirs(d, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        cmd = ["ros2", "launch", "dupe_sim_gazebo", "sim.launch.py", f"scenario:={sp}",
               "headless:=false", f"localization:={M.LOCALIZATION[r['evaluate']['localization']]}",
               f"log_file:={os.path.join(d, f'run_{stamp}.csv')}",
               f"exit_on_finish:={'false' if a.keep_open else 'true'}"]
        print(f"\nopening the simulation (one run, logs -> {d}/)\n  " + " ".join(cmd) + "\n")
        rviz = None
        if a.belief:                 # second window: what the robot believes (RViz)
            cfg = os.path.join(share_dir(), "rviz", "belief.rviz")
            rviz = subprocess.Popen(["rviz2", "-d", cfg, "--ros-args", "-p", "use_sim_time:=true"],
                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            print("belief panel: RViz (the robot's own map, tracked agents, predicted zones, plan)")
        try:
            rc = subprocess.call(cmd)
        finally:
            if rviz is not None and rviz.poll() is None:
                rviz.terminate()
        try:                                     # replay of this run
            replay, sc, box, bg = _replay_setup(r)
            data = replay.load_run(d, stamp)
            if data:
                out = os.path.join(d, f"replay_{stamp}.html")
                with open(out, "w") as fh:
                    fh.write(replay.page(f"{r['name']}: run of {stamp}",
                                         replay.player_html([data], sc, bg, box)))
                print(f"\nreplay -> {where(out)}")
        except Exception as e:
            print(f"(replay skipped: {e!r})")
        if r["mission"]["kind"] == "path":       # quick path-following result
            try:
                from ament_index_python.packages import get_package_prefix
                sys.path.insert(0, os.path.join(get_package_prefix("dupe_sim_evaluation"),
                                                "lib", "dupe_sim_evaluation"))
                import path_eval
                m = path_eval.evaluate(d, stamp, sp)
                if m:
                    print(f"\npath following: cross-track error mean {m['path_xte_mean']:.2f} m, "
                          f"95 % {m['path_xte_p95']:.2f} m, max {m['path_xte_max']:.2f} m; "
                          f"{m['path_done_pct']:.0f} % of the path covered")
            except Exception as e:
                print(f"(path scoring skipped: {e!r})")
        sys.exit(rc)
    runs = a.runs or r["evaluate"]["runs"]
    if a.runs:
        import yaml
        with open(bp) as f:
            b = yaml.safe_load(f)
        b["seeds"] = list(range(1, runs + 1))
        with open(bp, "w") as f:
            yaml.safe_dump(b, f, sort_keys=False, default_flow_style=None)
    cmd = ["ros2", "run", "dupe_sim_evaluation", "bench_run.py", bp]
    print(f"\n{runs} headless runs (resumable: run the same command again to continue)\n")
    rc = subprocess.call(cmd)
    if rc == 0:
        write_report(r)
    sys.exit(rc)


def _scenario(r):
    import yaml
    with open(os.path.join(M.mission_dir(r), f"{r['name']}.yaml")) as f:
        return yaml.safe_load(f)


def _replay_setup(r):
    import replay
    sc = _scenario(r)
    box = replay.view_box(sc)
    return replay, sc, box, replay.background_png(sc, height_grid(sc), box)


def _worst(rows, path):
    """Index of the run to show first: a failed run, else the largest path deviation /
    position error."""
    import report as R
    def key(r):
        fail = R.f(r.get("success")) != 1
        dev = R.f(r.get("path_xte_max") if path else r.get("pose_err_max")) or 0.0
        return (fail, int(R.f(r.get("contact_atfault")) or 0), dev)
    return max(range(len(rows)), key=lambda i: key(rows[i])) if rows else 0


def write_report(r):
    import report
    res = os.path.expanduser(f"~/dupe_sim_logs/bench/{M.bench_name(r)}/results.csv")
    if not os.path.exists(res):
        sys.exit(f"no runs yet ({res}); run: dupe_sim run <mission.yaml>")
    d = M.mission_dir(r)
    rows = [x for x in report.load_rows(res) if str(x.get("status", "")).startswith("ok")]
    rows.sort(key=lambda x: int(x["run_id"].rsplit("_s", 1)[-1]))
    frag, css = "", ""
    try:
        replay, sc, box, bg = _replay_setup(r)
        runs_dir = os.path.join(os.path.dirname(res), "runs")
        runs, kept = [], []
        path = r["mission"]["kind"] == "path"
        for x in rows:
            data = replay.load_run(runs_dir, x["run_id"])
            if data is None:
                continue
            n = x["run_id"].rsplit("_s", 1)[-1]
            ok = "completed" if report.f(x.get("success")) == 1 else "NOT completed"
            dev = report.f(x.get("path_xte_max") if path else x.get("pose_err_max"))
            data["label"] = (f"run {n}: {ok}, " + (f"max {dev:.1f} m from path" if path
                             else f"position error {dev:.2f} m") if dev is not None else
                             f"run {n}: {ok}")
            runs.append(data)
            kept.append(x)
        if runs:
            frag = replay.player_html(runs, sc, bg, box, start=_worst(kept, path))
            css = replay.PLAYER_CSS
    except Exception as e:                       # the report must not fail over the replay
        print(f"(replay skipped: {e!r})")
    out = report.build(r, rows, os.path.join(d, "preview.png"), os.path.join(d, "report.html"),
                       frag, css)
    print(f"\nreport -> {where(out)}")


def cmd_replay(a):
    r, _, _ = do_build(a.file, quiet=True)
    replay, sc, box, bg = _replay_setup(r)
    if a.view_log:
        runs_dir, rid = os.path.dirname(a.view_log), os.path.basename(a.view_log)[4:-4]
    else:
        runs_dir = os.path.expanduser(f"~/dupe_sim_logs/bench/{M.bench_name(r)}/runs")
        rid = f"{r['evaluate']['planner']}_{r['name']}_" \
              f"{M.LOCALIZATION[r['evaluate']['localization']]}_s{a.run}"
    data = replay.load_run(runs_dir, rid)
    if data is None:
        sys.exit(f"no logs for {rid} in {runs_dir}")
    d = M.mission_dir(r)
    out = os.path.join(d, f"replay_{rid}.html")
    with open(out, "w") as fh:
        fh.write(replay.page(f"{r['name']}: {rid}", replay.player_html([data], sc, bg, box)))
    print(f"replay -> {where(out)}")
    if a.video:
        v = replay.video(data, sc, bg, box, os.path.join(d, f"replay_{rid}.mp4"),
                         speed=a.speed)
        print(f"video  -> {v}" + ("" if v.endswith(".mp4") else
                                  "   (GIF: install ffmpeg for MP4: sudo apt install ffmpeg)"))


def cmd_report(a):
    r, _, bp = do_build(a.file, quiet=True)
    if a.rescore:                    # re-score the saved runs (after an evaluator update)
        subprocess.call(["ros2", "run", "dupe_sim_evaluation", "bench_run.py", bp, "--rescore"])
    write_report(r)


def main():
    p = argparse.ArgumentParser(prog="dupe_sim", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("new", help="write a mission file to start from")
    s.add_argument("name")
    s.add_argument("--example", help="start from this example instead of the template")
    s.set_defaults(fn=cmd_new)
    s = sub.add_parser("examples", help="list example missions")
    s.set_defaults(fn=cmd_examples)
    s = sub.add_parser("presets", help="terrain shapes, surfaces, planners")
    s.set_defaults(fn=cmd_presets)
    s = sub.add_parser("check", help="check a mission file")
    s.add_argument("file")
    s.set_defaults(fn=cmd_check)
    s = sub.add_parser("build", help="build a mission + preview picture")
    s.add_argument("file")
    s.set_defaults(fn=cmd_build)
    s = sub.add_parser("replay", help="replay one run (HTML player; --video for MP4)")
    s.add_argument("file")
    s.add_argument("--run", type=int, default=1, help="run number (seed)")
    s.add_argument("--view-log", help=argparse.SUPPRESS)
    s.add_argument("--video", action="store_true", help="also render an MP4 (or GIF)")
    s.add_argument("--speed", type=float, default=4.0, help="video speed-up (default 4x)")
    s.set_defaults(fn=cmd_replay)
    s = sub.add_parser("report", help="write the expected-error report from the runs so far")
    s.add_argument("file")
    s.add_argument("--rescore", action="store_true",
                   help="re-score the saved runs first (no new simulation)")
    s.set_defaults(fn=cmd_report)
    s = sub.add_parser("run", help="run a mission")
    s.add_argument("file")
    s.add_argument("--view", action="store_true", help="one run with the 3D window")
    s.add_argument("--belief", action="store_true",
                   help="with --view: also open the robot's-belief panel (RViz)")
    s.add_argument("--keep-open", action="store_true",
                   help="with --view: keep the window open when the mission ends")
    s.add_argument("--runs", type=int, help="override evaluate.runs")
    s.set_defaults(fn=cmd_run)
    a = p.parse_args()
    if a.cmd in ("build", "run", "report", "replay"):
        ensure_calib()
    a.fn(a)


if __name__ == "__main__":
    main()
