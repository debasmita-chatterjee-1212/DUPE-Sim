#!/usr/bin/env python3
"""Gate 1 performance sweep for DUPE-Sim.

For each configuration it builds a world, runs Gazebo headless, drives the robot in a
circle, and records real-time factor (RTF), CPU and RAM. Results go to results.csv and
the richest configuration with mean RTF >= threshold is written to laptop.yaml.

Run from this folder:  python3 sweep.py            (full sweep, about 25-30 min)
                       python3 sweep.py --quick    (4 configs, about 4 min)
Needs: Gazebo Harmonic (`gz sim`), numpy. No ROS needed for this gate.
"""
import argparse
import csv
import itertools
import os
import re
import signal
import subprocess
import threading
import time

from gen_heightmap import make_heightmap, write_png
from make_world import WORLD_NAME, world_sdf

RTF_RE = re.compile(r"real_time_factor:\s*([0-9.eE+-]+)")
POS_RE = re.compile(r"position\s*\{([^}]*)\}")


def cpu_times():
    with open("/proc/stat") as f:
        vals = list(map(int, f.readline().split()[1:]))
    idle = vals[3] + vals[4]  # idle + iowait
    return sum(vals), idle


def mem_used_mb():
    info = {}
    with open("/proc/meminfo") as f:
        for line in f:
            k, v = line.split(":")
            info[k] = int(v.split()[0])
    return (info["MemTotal"] - info["MemAvailable"]) / 1024


def gz(cmd, timeout=None):
    return subprocess.run(["gz"] + cmd, capture_output=True, text=True, timeout=timeout)


def scan_ok(timeout=15):
    try:
        r = gz(["topic", "-e", "-t", "/scan", "-n", "1"], timeout=timeout)
        return "ranges" in r.stdout or "count" in r.stdout
    except subprocess.TimeoutExpired:
        return False


def robot_xy(timeout=10):
    """Current (x, y) from odometry; fields equal to 0 are omitted by protobuf text."""
    try:
        r = gz(["topic", "-e", "-t", "/model/ugv/odometry", "-n", "1"], timeout=timeout)
    except subprocess.TimeoutExpired:
        return None
    m = POS_RE.search(r.stdout)
    if not m:
        return None
    vals = dict(re.findall(r"([xyz]):\s*([-0-9.eE+]+)", m.group(1)))
    return float(vals.get("x", 0.0)), float(vals.get("y", 0.0))


def drive(times=10):
    for _ in range(times):
        gz(["topic", "-t", "/model/ugv/cmd_vel", "-m", "gz.msgs.Twist",
            "-p", "linear: {x: 0.5}, angular: {z: 0.2}"], timeout=10)
        time.sleep(0.1)


def run_config(cfg, args, logdir):
    hm = f"terrain_{cfg['hm']}_s{args.seed}.png"
    if not os.path.exists(hm):
        write_png(hm, make_heightmap(cfg["hm"], args.seed, 0.5, 64.0, 3.0))
    world = os.path.join(logdir, "world_current.sdf")
    with open(world, "w") as f:
        f.write(world_sdf(hm, 64.0, 3.0, cfg["beams"], cfg["vch"], cfg["rate"],
                          cfg["step"], args.render_engine))

    cmd = ["gz", "sim", "-s", "-r", "-v", "2", world]
    if not args.no_headless_rendering:
        cmd.insert(4, "--headless-rendering")
    name = "b{beams}_v{vch}_r{rate}_hm{hm}_dt{step}".format(**cfg)
    log = open(os.path.join(logdir, f"{name}.log"), "w")
    mem_before = mem_used_mb()
    sim = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        time.sleep(args.warmup)
        lidar = scan_ok()
        start_xy = robot_xy()
        drive()

        rtfs, peak_mem = [], 0.0
        stats = subprocess.Popen(["gz", "topic", "-e", "-t", f"/world/{WORLD_NAME}/stats"],
                                 stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                                 start_new_session=True)

        def reader():
            for line in stats.stdout:
                m = RTF_RE.search(line)
                if m:
                    rtfs.append(float(m.group(1)))

        threading.Thread(target=reader, daemon=True).start()
        t0, idle0 = cpu_times()
        end = time.time() + args.window
        positions, mid_done = [], False
        while time.time() < end:
            peak_mem = max(peak_mem, mem_used_mb())
            if not mid_done and time.time() > end - args.window / 2:
                positions.append(robot_xy())
                mid_done = True
            time.sleep(1)
        t1, idle1 = cpu_times()
        positions.append(robot_xy())
        os.killpg(stats.pid, signal.SIGTERM)
    finally:
        os.killpg(sim.pid, signal.SIGTERM)
        try:
            sim.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(sim.pid, signal.SIGKILL)
        log.close()
        time.sleep(3)

    busy = 100.0 * (1 - (idle1 - idle0) / max(t1 - t0, 1))
    pts = [p for p in positions if p is not None]
    moved = (max(((x - start_xy[0]) ** 2 + (y - start_xy[1]) ** 2) ** 0.5 for x, y in pts)
             if start_xy and pts else 0.0)
    rtf_mean = sum(rtfs) / len(rtfs) if rtfs else 0.0
    return {**cfg, "rtf_mean": round(rtf_mean, 3),
            "rtf_min": round(min(rtfs), 3) if rtfs else 0.0,
            "cpu_pct_all_cores": round(busy, 1),
            "ram_added_mb": round(peak_mem - mem_before, 0),
            "lidar_publishing": lidar, "robot_moved_m": round(moved, 2),
            "samples": len(rtfs)}


def richness(r):
    # Prefer 3D LiDAR, more beams, higher rate, finer terrain, then finer physics step.
    return (r["vch"], r["beams"], r["rate"], r["hm"], -r["step"])


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--quick", action="store_true", help="4 configs instead of 32")
    p.add_argument("--stress", action="store_true",
                   help="16 heavier configs to find the laptop's limit (about 15 min)")
    p.add_argument("--warmup", type=float, default=10.0, help="s before measuring")
    p.add_argument("--window", type=float, default=30.0, help="s of measurement")
    p.add_argument("--threshold", type=float, default=0.8, help="minimum mean RTF")
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--render-engine", default="ogre2")
    p.add_argument("--no-headless-rendering", action="store_true",
                   help="use if --headless-rendering (EGL) fails on your graphics driver")
    a = p.parse_args()

    if a.stress:
        grid = dict(beams=[360, 1024], vch=[16, 32], rate=[10, 20], hm=[257, 513],
                    step=[0.004])
    elif a.quick:
        grid = dict(beams=[360], vch=[1, 16], rate=[10], hm=[129, 257], step=[0.004])
    else:
        grid = dict(beams=[180, 360], vch=[1, 16], rate=[5, 10], hm=[129, 257],
                    step=[0.004, 0.01])
    configs = [dict(zip(grid, v)) for v in itertools.product(*grid.values())]
    logdir = "logs"
    os.makedirs(logdir, exist_ok=True)

    results = []
    for i, cfg in enumerate(configs, 1):
        print(f"[{i}/{len(configs)}] {cfg} ...", flush=True)
        r = run_config(cfg, a, logdir)
        print(f"    RTF {r['rtf_mean']} (min {r['rtf_min']}), CPU {r['cpu_pct_all_cores']}%, "
              f"RAM +{r['ram_added_mb']} MB, LiDAR ok: {r['lidar_publishing']}, "
              f"moved {r['robot_moved_m']} m", flush=True)
        results.append(r)

    with open("results.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(results[0]))
        w.writeheader()
        w.writerows(results)
    print("wrote results.csv")

    ok = [r for r in results if r["rtf_mean"] >= a.threshold and r["lidar_publishing"]
          and r["robot_moved_m"] >= 0.5]
    if not ok:
        print(f"No configuration reached RTF {a.threshold} with LiDAR publishing and the "
              "robot moving. "
              "Check logs/ and share results.csv.")
        return
    best = max(ok, key=richness)
    with open("laptop.yaml", "w") as f:
        f.write("# Gate 1 result: richest config with mean RTF >= %.2f\n" % a.threshold)
        f.write("lidar:\n  horizontal_beams: %d\n  vertical_channels: %d\n  rate_hz: %g\n"
                % (best["beams"], best["vch"], best["rate"]))
        f.write("terrain:\n  heightmap_px: %d\n  size_xy_m: 64\n  size_z_m: 3\n" % best["hm"])
        f.write("physics:\n  max_step_size_s: %g\n" % best["step"])
        f.write("measured:\n  rtf_mean: %.3f\n  cpu_pct_all_cores: %.1f\n  ram_added_mb: %d\n"
                % (best["rtf_mean"], best["cpu_pct_all_cores"], best["ram_added_mb"]))
    print(f"best: {best}\nwrote laptop.yaml")


if __name__ == "__main__":
    main()
