#!/usr/bin/env python3
"""Score the robot's obstacle tracks against the true agents.

Everything is compared robot-relative (what a planner needs: where the obstacle is from
the robot): the track as seen from the robot's own pose estimate vs the agent as seen from
the robot's true pose. So the robot's own drift does not count against the tracker.

Per time window (default: before / during / after the rain ramp of the rain scenarios):
  in range   agent-scans with the agent within --range m of the robot
  visible    of those, agent-scans with a line of sight from the LiDAR to the agent over the
             true terrain (to its middle or its top) and inside the +-15 deg vertical field
  recall     share of in-range agent-scans matched by a confirmed track within --match m
  rec vis    the same over visible agent-scans only: the tracker's own quality, without
             agents hidden behind hills
  false/s    confirmed tracks matching no agent, per second
  pos / vel  RMSE of matched tracks (m, m/s)
  id sw      times an agent's matched track id changed
  2sig       share of matched tracks whose position error is inside the track's own 95 %
             ellipse (Mahalanobis^2 <= 5.99): 95 % if the tracker's uncertainty were honest

  ros2 run dupe_sim_evaluation track_eval.py                # newest run with tracks
  ros2 run dupe_sim_evaluation track_eval.py --last 2       # e.g. agents_dry, agents_rain
"""
import argparse
import glob
import math
import os

import sys

import warnings

import numpy as np

warnings.filterwarnings("ignore", message="Some errors were detected")  # cut-off last log line
from ament_index_python.packages import get_package_prefix

sys.path.insert(0, os.path.join(get_package_prefix("dupe_sim_gazebo"), "lib", "dupe_sim_gazebo"))
from terrain_model import HeightGrid  # noqa: E402

LOGS = os.path.expanduser("~/dupe_sim_logs")


def load(path):
    return np.genfromtxt(path, delimiter=",", names=True, invalid_raise=False)


def rot(yaw, v):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def visible(grid, sensor, target_xy, ground_z, height, fov=math.radians(15)):
    """Line of sight from the LiDAR to the middle or top of an agent over the true terrain,
    and inside the vertical field of view (robot tilt ignored)."""
    for frac in (0.5, 0.95):
        tz = ground_z + frac * height
        dx, dy, dz = target_xy[0] - sensor[0], target_xy[1] - sensor[1], tz - sensor[2]
        dist = math.hypot(dx, dy)
        if dist < 0.5 or abs(math.atan2(dz, dist)) > fov:
            continue
        f = np.linspace(0.05, 0.95, max(10, int(dist / 0.1)))
        terrain = grid.height(sensor[0] + f * dx, sensor[1] + f * dy)
        if np.all(terrain < sensor[2] + f * dz - 0.02):
            return True
    return False


def evaluate(tracks_path, a, grid, verbose=True):
    stamp = os.path.basename(tracks_path).replace("tracks_", "", 1).replace(".csv", "")
    logs = os.path.dirname(os.path.abspath(tracks_path))  # sibling logs of the same run
    run = os.path.join(logs, f"run_{stamp}.csv")
    agents_p = os.path.join(logs, f"agents_{stamp}.csv")
    snaps = sorted(glob.glob(os.path.join(logs, f"emap_{stamp}", "t_*.npz")))
    if not (os.path.exists(run) and os.path.exists(agents_p) and snaps):
        print(f"{tracks_path}: needs run_, agents_ and emap_ logs of the same run")
        return None
    tr = load(tracks_path)
    tr = tr[np.isfinite(tr["t"])]
    gt = load(run)
    ag = np.genfromtxt(agents_p, delimiter=",", names=True, dtype=None, encoding=None,
                       invalid_raise=False)
    names = sorted(set(ag["agent"]))
    A = {n: ag[ag["agent"] == n] for n in names}
    init_t = float(np.load(snaps[0])["init_t"])
    yaw0 = float(np.interp(init_t, gt["t"], np.unwrap(gt["gt_yaw"])))

    scans = tr[tr["id"] == 0]
    tracks = tr[tr["id"] > 0]
    windows = [(0, 30, "before rain (t < 30 s)"), (30, 40, "rain ramp (30-40 s)"),
               (40, 1e9, "full rain / later (t >= 40 s)")]
    stats = {w[2]: dict(inrange=0, matched=0, vis=0, vis_matched=0, false=0, dur=0.0, pe=[],
                        ve=[], nees=[]) for w in windows}
    types = {n: str(A[n]["type"][0]) for n in names}
    last_id = {}
    id_sw = {w[2]: 0 for w in windows}
    dt_scan = np.median(np.diff(scans["t"])) if len(scans) > 1 else 0.1

    for row in scans:
        t = float(row["t"])
        w = next(x[2] for x in windows if x[0] <= t < x[1])
        st = stats[w]
        st["dur"] += dt_scan
        # robot: estimate (map frame) and truth (world)
        rx_e, ry_e, ryaw_e = float(row["robot_x"]), float(row["robot_y"]), float(row["robot_yaw"])
        rx_t = np.interp(t, gt["t"], gt["gt_x"])
        ry_t = np.interp(t, gt["t"], gt["gt_y"])
        ryaw_t = np.interp(t, gt["t"], np.unwrap(gt["gt_yaw"]))
        sensor = (rx_t, ry_t, float(np.interp(t, gt["t"], gt["gt_z"])) + 0.30)
        # agents relative to the true robot, in the robot frame
        rel_a = {}
        vis_a = set()
        for n in names:
            d = A[n]
            ax, ay = np.interp(t, d["t"], d["x"]), np.interp(t, d["t"], d["y"])
            rel = rot(-ryaw_t, (ax - rx_t, ay - ry_t))
            if math.hypot(*rel) <= a.range:
                h = np.interp(t, d["t"], np.unwrap(d["heading"]))
                sp = np.interp(t, d["t"], d["speed"])
                v_rel = rot(-ryaw_t, (sp * math.cos(h), sp * math.sin(h)))
                rel_a[n] = (rel, v_rel)
                height = 0.5 if types[n] == "vehicle" else 1.7
                if grid.valid and visible(grid, sensor, (ax, ay),
                                          float(np.interp(t, d["t"], d["z"])), height):
                    vis_a.add(n)
        st["inrange"] += len(rel_a)
        # confirmed tracks at this scan, relative to the estimated robot
        cur = tracks[np.abs(tracks["t"] - t) < 1e-6]
        rel_t = []
        for c in cur:
            rel = rot(-ryaw_e, (c["x"] - rx_e, c["y"] - ry_e))
            v_rel = rot(-ryaw_e, (c["vx"], c["vy"]))
            P = np.array([[c["sxx"], c["sxy"]], [c["sxy"], c["syy"]]])
            rel_t.append((int(c["id"]), rel, v_rel, P))
        pairs = sorted((math.hypot(*(tt[1] - ra[0])), i, n)
                       for i, tt in enumerate(rel_t) for n, ra in rel_a.items())
        used_t, used_a = set(), set()
        for dist, i, n in pairs:
            if dist > a.match:
                break
            if i in used_t or n in used_a:
                continue
            used_t.add(i)
            used_a.add(n)
            tid, rel, v_rel, P = rel_t[i]
            e = rel - rel_a[n][0]
            st["pe"].append(dist)
            st["ve"].append(math.hypot(*(v_rel - rel_a[n][1])))
            e_map = rot(ryaw_e, e)            # error in the map frame, where P lives
            try:
                st["nees"].append(float(e_map @ np.linalg.solve(P, e_map)))
            except np.linalg.LinAlgError:
                pass
            if n in last_id and last_id[n] != tid:
                id_sw[w] += 1
            last_id[n] = tid
        st["matched"] += len(used_a)
        st["vis"] += len(vis_a)
        st["vis_matched"] += len(used_a & vis_a)
        st["false"] += len(rel_t) - len(used_t)

    # whole-run summary (returned; used by the benchmark runner)
    tot = {k: sum(st[k] for st in stats.values()) for k in
           ("inrange", "matched", "vis", "vis_matched", "false", "dur")}
    pe_all = [v for st in stats.values() for v in st["pe"]]
    ne_all = [v for st in stats.values() for v in st["nees"]]
    summary = dict(
        recall=100 * tot["matched"] / tot["inrange"] if tot["inrange"] else float("nan"),
        recall_vis=100 * tot["vis_matched"] / tot["vis"] if tot["vis"] else float("nan"),
        visible=100 * tot["vis"] / tot["inrange"] if tot["inrange"] else float("nan"),
        false_rate=tot["false"] / tot["dur"] if tot["dur"] else float("nan"),
        pos_rmse=math.sqrt(np.mean(np.square(pe_all))) if pe_all else float("nan"),
        track_2sig=100 * np.mean(np.array(ne_all) <= 5.99) if ne_all else float("nan"),
        id_switches=sum(id_sw.values()),
        pos_err=np.array(pe_all))
    if not verbose:
        return summary
    print(f"\ntracks: {tracks_path}")
    print("  window                         in range visible  recall rec vis  false/s  pos RMSE"
          "  vel RMSE  id sw   2sig")
    for _, _, w in windows:
        st = stats[w]
        if st["dur"] == 0:
            continue
        rec = 100 * st["matched"] / st["inrange"] if st["inrange"] else float("nan")
        rv = 100 * st["vis_matched"] / st["vis"] if st["vis"] else float("nan")
        pe = math.sqrt(np.mean(np.square(st["pe"]))) if st["pe"] else float("nan")
        ve = math.sqrt(np.mean(np.square(st["ve"]))) if st["ve"] else float("nan")
        cons = 100 * np.mean(np.array(st["nees"]) <= 5.99) if st["nees"] else float("nan")
        print(f"  {w:30s} {st['inrange']:8d} {st['vis']:7d}  {rec:5.0f}%  {rv:5.0f}%"
              f"  {st['false'] / st['dur']:7.2f}"
              f"  {pe:7.2f} m  {ve:5.2f} m/s  {id_sw[w]:5d}  {cons:4.0f}%")
    print(f"  (agents: {', '.join(names)}; within {a.range:.0f} m; match <= {a.match} m)")
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("files", nargs="*")
    p.add_argument("--last", type=int, default=1)
    p.add_argument("--range", type=float, default=15.0)
    p.add_argument("--match", type=float, default=1.0)
    p.add_argument("--px", type=int, default=513)
    p.add_argument("--seed", type=int, default=7)
    a = p.parse_args()
    grid = HeightGrid(os.path.expanduser(f"~/.dupe_sim/height_{a.px}_s{a.seed}.bin"))
    if not grid.valid:
        print("warning: no height grid: visibility not computed")
    files = a.files or sorted(glob.glob(os.path.join(LOGS, "tracks_*.csv")),
                              key=os.path.getmtime)[-a.last:]
    if not files:
        raise SystemExit("no ~/dupe_sim_logs/tracks_*.csv: run a scenario with agents")
    for f in files:
        evaluate(f, a, grid)


if __name__ == "__main__":
    main()
