#!/usr/bin/env python3
"""DUPE-Sim benchmark runner: every condition x seed, unattended, resumable.

A benchmark file (dupe_sim_evaluation/benchmarks/<name>.yaml, or any .yaml path) lists the
planners, scenarios, localisation modes and seeds. The runner launches each combination
headless, one after another, scores it with nav_eval / emap_eval / track_eval, and appends
one row per run to results.csv. Re-running the same command skips runs that already
succeeded, so an interrupted benchmark (Ctrl-C, power cut) just continues.

  ros2 run dupe_sim_evaluation bench_run.py b1                 # run (or resume) benchmark b1
  ros2 run dupe_sim_evaluation bench_run.py b1 --dry-run       # list the runs, start nothing
  ros2 run dupe_sim_evaluation bench_run.py b1 --only nav_rain # only runs whose id contains it
  ros2 run dupe_sim_evaluation bench_run.py b1 --seeds 1-3     # only seeds 1, 2, 3
  ros2 run dupe_sim_evaluation bench_run.py b1 --rescore       # re-score finished runs only
  ros2 run dupe_sim_evaluation bench_summary.py b1             # table: mean +- 95 % CI

Output: ~/dupe_sim_logs/bench/<name>/
  results.csv        one row per run: condition, seed, status, all metrics
  runs/              the runs' own logs (run_, nav_, emap_, tracks_, ... <run id>)
  launch/<id>.log    full launch output of each run
  scen/<id>/         the scenario file each run used (seeded copy)

What a seed changes (nuisance randomness, not the condition):
  - LiDAR weather noise / dropouts / clutter (scenario lidar.seed)
  - MPPI sampling (planner.seed)
  - agents: each agent's speed x U(1 - j, 1 + j) (j = agent_speed_jitter), random-walk seeds
Gazebo/ROS timing adds its own run-to-run variation on top.
"""
import argparse
import copy
import csv
import glob
import math
import os
import signal
import subprocess
import sys
import time
import types

import warnings

import numpy as np
import yaml

# the agents log's last line can be cut short when Gazebo is stopped; the evaluators skip it,
# so the per-run warning is noise
warnings.filterwarnings("ignore", message="Some errors were detected")

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

FIELDS = [
    "run_id", "planner", "scenario", "localization", "seed", "factors", "status", "attempts",
    "wall_s", "finished_at",
    # navigation (nav_eval)
    "n_goals", "n_reached", "n_believed", "success", "t_done", "path", "speed", "miss",
    "drift_pct", "pose_err_max", "contact_s", "clearance", "roll_max", "pitch_max", "steep_s",
    "stuck_s",
    # map (emap_eval)
    "map_drift_xy_max", "map_drift_z_end", "map_near_rmse", "map_rel_rmse", "map_rel_2sig",
    "map_sigma", "map_rel_2sig_cal", "map_sigma_cal", "map_calib_c",
    # tracking (track_eval)
    "trk_recall", "trk_recall_vis", "trk_visible", "trk_false_rate", "trk_pos_rmse",
    "trk_2sig", "trk_id_switches", "contact_events", "contact_atfault",
    # prediction radii vs ground truth (pred_eval): coverage % and mean radius
    "pred_cov_rc", "pred_cov_rcq", "pred_cov_rq", "pred_rad_rc", "pred_rad_rq",
    "pred_cov_rr", "pred_rad_rr",
    # planner B4: share of planning steps with relaxed margins (rho > 0) and mean rho
    "relax_share", "relax_mean",
    # disruption of the agents by the robot (disruption.py)
    "disrupt_slow_s", "disrupt_deflect_m", "disrupt_dev_ms", "disrupt_dev_max",
    "disrupt_intrude_s",
    # path missions (platform): cross-track error of the true pose, share of the path covered
    "path_xte_mean", "path_xte_p95", "path_xte_max", "path_done_pct",
    # goal missions (platform): largest / mean distance from the straight route between goals
    "route_dev_mean", "route_dev_max",
]


def bench_file(name):
    if name.endswith(".yaml") and os.path.exists(name):
        return name
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory("dupe_sim_evaluation"), "benchmarks",
                         name + ".yaml")
        if os.path.exists(p):
            return p
    except Exception:
        pass
    p = os.path.join(HERE, "..", "benchmarks", name + ".yaml")     # source tree
    if os.path.exists(p):
        return p
    raise SystemExit(f"benchmark '{name}' not found (give a .yaml path or a name in "
                     "dupe_sim_evaluation/benchmarks/)")


def scenario_file(name):
    if name.endswith(".yaml"):
        return os.path.expanduser(name)
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory("dupe_sim_gazebo"), "scenarios", name + ".yaml")


def shown(path):
    """A path as the user sees it: inside the platform's Docker image, ~/dupe_sim_logs is the
    host folder ./dupe_sim_logs."""
    if os.environ.get("DUPE_SIM_IN_DOCKER"):
        logs = os.path.expanduser("~/dupe_sim_logs")
        if path.startswith(logs):
            return "./dupe_sim_logs" + path[len(logs):]
    return path


def terrain_shape(cfg):
    """(px, seed, size_xy, size_z, roughness) the runs drive on. A scenario's terrain_shape
    (missions) wins over the benchmark's terrain_px / terrain_seed."""
    shape = {}
    scen = cfg["scenarios"]
    first = scen[0] if isinstance(scen, list) else next(iter(scen))
    try:
        with open(scenario_file(first)) as f:
            shape = (yaml.safe_load(f) or {}).get("terrain_shape") or {}
    except Exception:
        pass
    return (int(shape.get("px", cfg.get("terrain_px", 513))),
            int(shape.get("seed", cfg.get("terrain_seed", 7))),
            float(shape.get("size_xy", 64.0)), float(shape.get("size_z", 3.0)),
            float(shape.get("roughness", 0.5)))


def height_grid_path(cfg):
    """Ground-truth height grid file; same naming as sim.launch.py (terrain_tag). Generated
    here if missing (a new mission terrain before its first run), since an absent grid would
    silently mean flat ground to the evaluators."""
    px, seed, xy, z, r = terrain_shape(cfg)
    tag = f"{px}_s{seed}" + ("" if (xy, z, r) == (64.0, 3.0, 0.5) else f"_x{xy:g}_z{z:g}_r{r:g}")
    path = os.path.expanduser(f"~/.dupe_sim/height_{tag}.bin")
    if not os.path.exists(path):
        from gen_heightmap import make_heightmap            # dupe_sim_gazebo lib
        from make_terrain_world import write_height_grid
        os.makedirs(os.path.dirname(path), exist_ok=True)
        write_height_grid(path, make_heightmap(px, seed, r, xy, 3.0), xy, z)
        print(f"  height grid generated: {path}")
    return path


def plan_runs(cfg):
    planners = cfg.get("planners") or {"B1": {}}
    scen = cfg["scenarios"]
    if isinstance(scen, list):
        scen = {s: {} for s in scen}
    runs = []
    for pname in planners:
        for sname, factors in scen.items():
            # a scenario may be given as a .yaml path (missions): its file name labels the runs
            label = (os.path.splitext(os.path.basename(sname))[0] if sname.endswith(".yaml")
                     else sname)
            for loc in cfg.get("localization", ["wio"]):
                for seed in cfg.get("seeds", [1]):
                    runs.append(dict(run_id=f"{pname}_{label}_{loc}_s{seed}", planner=pname,
                                     scenario=label, scenario_path=sname,
                                     localization=loc, seed=int(seed),
                                     factors=";".join(f"{k}={v}" for k, v in
                                                      (factors or {}).items())))
    # interleave seeds outermost, so a partial benchmark still covers every condition
    runs.sort(key=lambda r: (r["seed"], r["planner"], r["scenario"], r["localization"]))
    return runs, planners


def seeded_scenario(cfg, planners, run, out_dir):
    src = run.get("scenario_path") or run["scenario"]
    with open(scenario_file(src)) as f:
        sc = yaml.safe_load(f)
    sc = copy.deepcopy(sc)
    seed = run["seed"]
    rng = np.random.default_rng(10_000 + seed)
    lid = dict(sc.get("lidar") or {})
    lid["seed"] = seed
    sc["lidar"] = lid
    pl = dict(sc.get("planner") or {})
    pl.update(planners[run["planner"]] or {})
    pl["seed"] = seed
    sc["planner"] = pl
    jit = float(cfg.get("agent_speed_jitter", 0.1))
    for ag in sc.get("agents") or []:
        ag["speed"] = round(float(ag.get("speed", 1.0)) * float(rng.uniform(1 - jit, 1 + jit)), 3)
        if "seed" in ag or ag.get("motion") == "random_walk":
            ag["seed"] = int(ag.get("seed", 0)) * 1000 + seed
    if "duration" in cfg:
        sc["duration"] = float(cfg["duration"])
    d = os.path.join(out_dir, "scen", run["run_id"])
    os.makedirs(d, exist_ok=True)
    # keep the scenario's own name: the world file is named after it and gets reused
    path = os.path.join(d, os.path.basename(scenario_file(src)))
    with open(path, "w") as f:
        f.write(f"# seeded copy for benchmark run {run['run_id']}\n")
        yaml.safe_dump(sc, f, sort_keys=False)
    return path, float(sc.get("duration", 150.0))


def cleanup():
    for pat in ("gz sim", "parameter_bridge", "ros_gz_bridge"):
        subprocess.run(["pkill", "-9", "-f", pat], stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL)
    time.sleep(2.0)
    kill_strays(quiet=True)          # orphaned ROS nodes too


def launch(run, scen_path, duration, out_dir, timeout_extra):
    runs_dir = os.path.join(out_dir, "runs")
    os.makedirs(runs_dir, exist_ok=True)
    os.makedirs(os.path.join(out_dir, "launch"), exist_ok=True)
    rid = run["run_id"]
    # remove leftovers of an earlier failed attempt
    for f in glob.glob(os.path.join(runs_dir, f"*_{rid}.csv")):
        os.remove(f)
    emap = os.path.join(runs_dir, f"emap_{rid}")
    if os.path.isdir(emap):
        for f in glob.glob(os.path.join(emap, "*")):
            os.remove(f)
    cmd = ["ros2", "launch", "dupe_sim_gazebo", "sim.launch.py", f"scenario:={scen_path}",
           "headless:=true", f"localization:={run['localization']}",
           f"log_file:={os.path.join(runs_dir, f'run_{rid}.csv')}"]
    log_path = os.path.join(out_dir, "launch", f"{rid}.log")
    t0 = time.time()
    with open(log_path, "w") as log:
        log.write("$ " + " ".join(cmd) + "\n")
        log.flush()
        p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            p.wait(timeout=duration + timeout_extra)
            timed_out = False
        except subprocess.TimeoutExpired:
            timed_out = True
            log.write(f"\n[bench_run] TIMEOUT after {duration + timeout_extra:.0f} s: killing\n")
        for sig in (signal.SIGINT, signal.SIGKILL):
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                break
            try:
                p.wait(timeout=15)
                break
            except subprocess.TimeoutExpired:
                continue
    cleanup()
    return time.time() - t0, timed_out


def check_logs(out_dir, rid):
    """A run counts as finished if its robot log, nav log and map snapshots exist and the nav
    log covers most of the scenario (or ends with the planner's 'done' row)."""
    runs_dir = os.path.join(out_dir, "runs")
    run = os.path.join(runs_dir, f"run_{rid}.csv")
    nav = os.path.join(runs_dir, f"nav_{rid}.csv")
    snaps = glob.glob(os.path.join(runs_dir, f"emap_{rid}", "t_*.npz"))
    if not (os.path.exists(run) and os.path.exists(nav) and snaps):
        return False, "missing logs"
    with open(run) as f:
        n_run = sum(1 for _ in f)
    with open(nav) as f:
        n_nav = sum(1 for _ in f)
    if n_run < 200 or n_nav < 50:
        return False, f"short logs (run {n_run} rows, nav {n_nav} rows)"
    return True, "ok"


def nanf(v):
    try:
        v = float(v)
    except (TypeError, ValueError):
        return ""
    return "" if not math.isfinite(v) else f"{v:.4g}"


def score(out_dir, rid, cfg, grid):
    import contact_check
    import emap_eval
    import nav_eval
    import pred_eval
    import track_eval
    runs_dir = os.path.join(out_dir, "runs")
    row = {}
    goals = []
    sc_files = glob.glob(os.path.join(out_dir, "scen", rid, "*.yaml"))
    if sc_files:
        with open(sc_files[0]) as fh:
            goals = (yaml.safe_load(fh) or {}).get("goals") or []
    a = types.SimpleNamespace(tol=float(cfg.get("goal_tol_eval", 0.75)), detail=False,
                              range=15.0, match=1.0, goals=goals)
    r = nav_eval.evaluate(os.path.join(runs_dir, f"nav_{rid}.csv"), a)
    if r:
        row.update(n_goals=r["n_goals"], n_reached=r["n_reached"], n_believed=r["n_believed"],
                   success=int(r["n_reached"] == r["n_goals"]), t_done=nanf(r["t_done"]),
                   path=nanf(r["path"]), speed=nanf(r["speed"]), miss=nanf(r["miss"]),
                   drift_pct=nanf(r["drift"]), pose_err_max=nanf(r["pose_err_max"]),
                   contact_s=nanf(r["contact"]), clearance=nanf(r["clear"]),
                   roll_max=nanf(r["roll"]), pitch_max=nanf(r["pitch"]),
                   steep_s=nanf(r["steep"]), stuck_s=nanf(r["stuck"]))
    navp = os.path.join(runs_dir, f"nav_{rid}.csv")
    if os.path.exists(navp):
        try:
            nv = np.genfromtxt(navp, delimiter=",", names=True, invalid_raise=False)
            if nv.size > 1 and "rho" in nv.dtype.names:
                rho = nv["rho"][np.isfinite(nv["rho"])]
                if len(rho):
                    row.update(relax_share=nanf(100 * np.mean(rho > 0)),
                               relax_mean=nanf(np.mean(rho)))
        except Exception:
            pass
    m = emap_eval.evaluate(os.path.join(runs_dir, f"emap_{rid}"), grid, 10.0, verbose=False)
    if m:
        row.update(map_drift_xy_max=nanf(m["drift_xy_max"]), map_drift_z_end=nanf(m["drift_z_end"]),
                   map_near_rmse=nanf(m["near_rmse"]), map_rel_rmse=nanf(m["rel_rmse"]),
                   map_rel_2sig=nanf(m["rel_2sig"]), map_sigma=nanf(m["sigma"]),
                   map_rel_2sig_cal=nanf(m.get("rel_2sig_cal")),
                   map_sigma_cal=nanf(m.get("sigma_cal")), map_calib_c=nanf(m.get("calib_c")))
    try:
        import path_eval
        import disruption
        pm = path_eval.evaluate(runs_dir, rid, disruption.scen_for(out_dir, rid))
        if pm:                  # path missions: path_eval's success / t_done replace nav's;
                                # goal missions: only the route detour is added
            row.update({k: nanf(v) for k, v in pm.items()})
    except Exception as e:
        print(f"    path scoring failed: {e!r}")
    try:
        import disruption
        sp = disruption.scen_for(out_dir, rid)
        dm = disruption.evaluate(runs_dir, rid, sp)
        if dm:
            row.update({k: nanf(v) for k, v in dm.items()})
    except Exception as e:                      # never lose a run's score over this metric
        print(f"    disruption scoring failed: {e!r}")
    ev = contact_check.check(runs_dir, rid, 0.0)
    if ev is not None:
        # at fault = the robot itself was moving towards the agent (> 0.1 m/s) at contact
        row.update(contact_events=len(ev),
                   contact_atfault=sum(1 for e in ev if e["r_close"] > 0.1))
    pp = os.path.join(runs_dir, f"pred_{rid}.csv")
    if os.path.exists(pp):
        q = pred_eval.evaluate(pp, verbose=False)
        if q:
            al = q["all"]
            row.update(pred_cov_rc=nanf(al["rc"]), pred_cov_rcq=nanf(al["rcq"]),
                       pred_cov_rq=nanf(al["rq"]), pred_rad_rc=nanf(al["rad_rc"]),
                       pred_rad_rq=nanf(al["rad_rq"]), pred_cov_rr=nanf(al.get("rr")),
                       pred_rad_rr=nanf(al.get("rad_rr")))
    tp = os.path.join(runs_dir, f"tracks_{rid}.csv")
    if os.path.exists(tp):
        t = track_eval.evaluate(tp, a, grid, verbose=False)
        if t:
            row.update(trk_recall=nanf(t["recall"]), trk_recall_vis=nanf(t["recall_vis"]),
                       trk_visible=nanf(t["visible"]), trk_false_rate=nanf(t["false_rate"]),
                       trk_pos_rmse=nanf(t["pos_rmse"]), trk_2sig=nanf(t["track_2sig"]),
                       trk_id_switches=t["id_switches"])
    return row


def read_results(path):
    if not os.path.exists(path):
        return {}
    with open(path) as f:
        return {r["run_id"]: r for r in csv.DictReader(f)}


def write_results(path, rows):
    tmp = path + ".tmp"
    with open(tmp, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction="ignore")
        w.writeheader()
        for r in rows.values():
            w.writerow(r)
    os.replace(tmp, path)


# Processes of a run (sim + nodes). A benchmark that was killed abruptly (terminal closed, laptop
# slept) can leave them running; they then talk to the next run's Gazebo over the same topics
# and write into its log files (seen: a corrupted map snapshot). Removed before every run.
STRAY = ("elevation_mapper.py", "object_tracker.py", "mppi_planner.py", "scenario_driver.py",
         "lidar_weather.py", "terrain_model.py", "parameter_bridge", "robot_state_publisher",
         "gz sim", "ros2 launch dupe_sim")


def kill_strays(quiet=False):
    me = {os.getpid(), os.getppid()}
    try:
        out = subprocess.run(["ps", "-eo", "pid=,args="], capture_output=True, text=True).stdout
    except OSError:
        return
    found = []
    for line in out.splitlines():
        pid_s, _, args = line.strip().partition(" ")
        if not pid_s.isdigit() or int(pid_s) in me or "bench_run.py" in args:
            continue
        if any(k in args for k in STRAY):
            found.append((int(pid_s), args))
    if not found:
        return
    if not quiet:
        print(f"  stopping {len(found)} leftover process(es) from an earlier run:")
        for pid, args in found[:8]:
            print(f"    {pid}  {args[:90]}")
    for sig in (signal.SIGTERM, signal.SIGKILL):
        for pid, _ in found:
            try:
                os.kill(pid, sig)
            except (ProcessLookupError, PermissionError):
                pass
        time.sleep(2.0)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("benchmark", help="name in dupe_sim_evaluation/benchmarks/ or a .yaml path")
    p.add_argument("--dry-run", action="store_true", help="list the runs and exit")
    p.add_argument("--only", default="",
                   help="only runs whose id contains this text (comma-separated: all of them)")
    p.add_argument("--seeds", default="", help="only these seeds, e.g. 1-3 or 1,2,5")
    p.add_argument("--rescore", action="store_true",
                   help="re-score runs whose logs exist; launch nothing")
    p.add_argument("--retry-failed", action="store_true",
                   help="also re-run runs recorded as failed")
    p.add_argument("--redo", action="store_true",
                   help="re-run the selected runs even if done (use with --only / --seeds)")
    a = p.parse_args()
    kill_strays()                    # leftovers of a benchmark that was killed abruptly

    path = bench_file(a.benchmark)
    with open(path) as f:
        cfg = yaml.safe_load(f)
    name = cfg.get("name", os.path.splitext(os.path.basename(path))[0])
    out_dir = os.path.expanduser(cfg.get("out_dir") or f"~/dupe_sim_logs/bench/{name}")
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "benchmark.yaml"), "w") as f:
        yaml.safe_dump(cfg, f, sort_keys=False)
    res_path = os.path.join(out_dir, "results.csv")
    runs, planners = plan_runs(cfg)
    if a.only:
        parts = [x for x in a.only.split(",") if x]
        runs = [r for r in runs if all(x in r["run_id"] for x in parts)]
    if a.seeds:
        keep = set()
        for part in a.seeds.split(","):
            lo, _, hi = part.partition("-")
            keep.update(range(int(lo), int(hi or lo) + 1))
        runs = [r for r in runs if r["seed"] in keep]
    results = read_results(res_path)

    if a.redo and not (a.only or a.seeds):
        raise SystemExit("--redo needs --only or --seeds (it would re-run everything)")
    todo = [r for r in runs
            if a.redo or not results.get(r["run_id"], {}).get("status", "").startswith("ok")
            and (a.retry_failed or results.get(r["run_id"], {}).get("status") != "failed")]
    est = sum(float(cfg.get("duration", 240)) + 60 for _ in todo) / 3600
    n_ok = sum(results.get(r["run_id"], {}).get("status", "").startswith("ok") for r in runs)
    n_fail = sum(results.get(r["run_id"], {}).get("status") == "failed" for r in runs)
    print(f"benchmark '{name}': {len(runs)} runs, {n_ok} done, {n_fail} failed"
          f"{' (re-run with --retry-failed)' if n_fail and not a.retry_failed else ''}, "
          f"{len(todo)} to go (~{est:.1f} h worst case)\n  results -> {shown(res_path)}")
    if a.dry_run:
        for r in runs:
            st = results.get(r["run_id"], {}).get("status") or "todo"
            print(f"  {r['run_id']:40s} {st}")
        return

    import emap_eval                      # puts dupe_sim_gazebo's lib on sys.path
    HeightGrid = emap_eval.HeightGrid
    grid = HeightGrid(height_grid_path(cfg))

    if a.rescore:
        for r in runs:
            ok, why = check_logs(out_dir, r["run_id"])
            if not ok:
                continue
            row = dict(results.get(r["run_id"], {}), **r)
            try:
                row.update(score(out_dir, r["run_id"], cfg, grid), status="ok")
                print(f"  rescored {r['run_id']}")
            except Exception as e:
                row.update(status="ok_unscored")
                print(f"  {r['run_id']}: scoring failed: {e!r}")
            results[r["run_id"]] = row
        write_results(res_path, results)
        return

    retries = int(cfg.get("max_attempts", 2))
    timeout_extra = float(cfg.get("timeout_extra_s", 240))
    t_start = time.time()
    for i, r in enumerate(todo):
        rid = r["run_id"]
        done_wall = time.time() - t_start
        eta = (f", ETA {done_wall / i * (len(todo) - i) / 60:.0f} min" if i else "")
        print(f"[{i + 1}/{len(todo)}] {rid}{eta}", flush=True)
        scen_path, duration = seeded_scenario(cfg, planners, r, out_dir)
        row = dict(r, status="failed", attempts=0)
        for attempt in range(1, retries + 1):
            cleanup()
            wall, timed_out = launch(r, scen_path, duration, out_dir, timeout_extra)
            ok, why = check_logs(out_dir, rid)
            row.update(attempts=attempt, wall_s=f"{wall:.0f}",
                       finished_at=time.strftime("%Y-%m-%d %H:%M:%S"))
            if ok:
                try:
                    row.update(score(out_dir, rid, cfg, grid), status="ok")
                except Exception as e:          # scoring bug: keep the run, flag it
                    row.update(status="ok_unscored")
                    print(f"    scoring failed: {e!r} (logs kept; fix and use --rescore)")
                break
            print(f"    attempt {attempt} failed: {why}{' (timeout)' if timed_out else ''}; "
                  f"see {os.path.join(out_dir, 'launch', rid + '.log')}")
        results[rid] = row
        write_results(res_path, results)
        if row["status"].startswith("ok"):
            dr = row.get("drift_pct")
            dr = f"{float(dr):.1f}" if dr not in (None, "") else "?"
            print(f"    goals {row.get('n_reached', '?')}/{row.get('n_goals', '?')}, "
                  f"drift {dr} %, wall {row['wall_s']} s", flush=True)
    print(f"\ndone. Summary:  ros2 run dupe_sim_evaluation bench_summary.py {name}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        cleanup()
        print("\ninterrupted: finished runs are saved; run the same command again to resume")
