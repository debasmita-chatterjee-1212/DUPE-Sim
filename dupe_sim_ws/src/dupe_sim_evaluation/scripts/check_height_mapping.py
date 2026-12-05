#!/usr/bin/env python3
"""Find how Gazebo maps the heightmap image onto world x/y, using a real robot log.

The robot's ground-truth frame (base_footprint) sits on the ground, so its logged z should
match the terrain height under (x, y). This rebuilds the same heightmap from its seed and
tests 16 candidate mappings: grid spacing size/N or size/(N-1), x flipped or not, y flipped
or not, rows/columns swapped or not. The best one is saved to
~/.dupe_sim/heightmap_mapping.yaml, which the launch file passes to the terrain plugin
(agents follow the terrain with it).

  ros2 run dupe_sim_evaluation check_height_mapping.py                 # newest terrain run
  ros2 run dupe_sim_evaluation check_height_mapping.py ~/dupe_sim_logs/run_<ts>.csv
"""
import argparse
import glob
import itertools
import os
import sys

import numpy as np
from ament_index_python.packages import get_package_prefix

sys.path.insert(0, os.path.join(get_package_prefix("dupe_sim_gazebo"), "lib", "dupe_sim_gazebo"))
from gen_heightmap import make_heightmap  # noqa: E402

OUT = os.path.expanduser("~/.dupe_sim/heightmap_mapping.yaml")


def height_at(h, x, y, spacing, flip_x, flip_y, transpose):
    """Bilinear terrain height; mirrors Heightmap::Height in TerrainDynamics.cc."""
    n = h.shape[0]
    half = spacing * (n - 1) / 2.0
    u = (x + half) / spacing
    v = (y + half) / spacing
    if flip_x:
        u = (n - 1) - u
    if flip_y:
        v = (n - 1) - v
    col, row = (v, u) if transpose else (u, v)
    col = np.clip(col, 0, n - 1 - 1e-9)
    row = np.clip(row, 0, n - 1 - 1e-9)
    c0, r0 = np.floor(col).astype(int), np.floor(row).astype(int)
    fc, fr = col - c0, row - r0
    return ((1 - fr) * ((1 - fc) * h[r0, c0] + fc * h[r0, c0 + 1])
            + fr * ((1 - fc) * h[r0 + 1, c0] + fc * h[r0 + 1, c0 + 1]))


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("log", nargs="?", default=None)
    p.add_argument("--px", type=int, default=513)
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--size-xy", type=float, default=64.0)
    p.add_argument("--size-z", type=float, default=3.0)
    a = p.parse_args()

    log = a.log
    if log is None:
        logs = sorted(glob.glob(os.path.expanduser("~/dupe_sim_logs/run_*.csv")),
                      key=os.path.getmtime)
        if not logs:
            sys.exit("no terrain run logs in ~/dupe_sim_logs")
        log = logs[-1]
    d = np.genfromtxt(log, delimiter=",", names=True)
    x, y, z = d["gt_x"], d["gt_y"], d["gt_z"]
    if np.ptp(z) < 0.3:
        sys.exit(f"{log}: height barely varies; use a run on the hilly terrain")

    h = make_heightmap(a.px, a.seed, 0.5, a.size_xy, 3.0).astype(np.float64) / 255.0 * a.size_z
    n = a.px
    results = []
    for spacing_mode, fx, fy, tr in itertools.product(("n", "n-1"), (False, True),
                                                      (False, True), (False, True)):
        spacing = a.size_xy / (n if spacing_mode == "n" else n - 1)
        g = height_at(h, x, y, spacing, fx, fy, tr)
        err = z - g
        offset = float(np.median(err))
        rmse = float(np.sqrt(np.mean((err - offset) ** 2)))
        results.append((rmse, offset, spacing_mode, fx, fy, tr))
    results.sort()

    print(f"log: {log}  ({len(z)} samples, robot z {z.min():.2f}..{z.max():.2f} m)")
    print(f"{'rmse (m)':>9} {'offset':>7}  spacing  flip_x flip_y transpose")
    for rmse, off, sm, fx, fy, tr in results[:6]:
        print(f"{rmse:9.3f} {off:7.3f}  size/{sm:<4} {str(fx):>6} {str(fy):>6} {str(tr):>9}")
    best = results[0]
    rmse, off, sm, fx, fy, tr = best
    # Orientation (flips, transpose) must win clearly. The two spacings differ by only
    # 1/N (at most ~6 cm at the map edge), so they may tie; the lower error is taken.
    other_orientation = next(r for r in results if r[3:] != best[3:])
    if rmse > 0.1 or other_orientation[0] < 3 * rmse:
        print("\nWARNING: no clear orientation (best rmse > 0.1 m, or another orientation "
              "is close). Not saving; send this output.")
        return
    same_orientation = next(r for r in results[1:] if r[3:] == best[3:])
    print(f"\norientation clear (next orientation: {other_orientation[0]:.3f} m); spacing "
          f"size/{sm} chosen over size/{same_orientation[2]} ({same_orientation[0]:.3f} m)")
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w") as f:
        f.write(f"# written by check_height_mapping.py from {os.path.basename(log)}\n")
        f.write(f"spacing: {sm}\nflip_x: {str(fx).lower()}\nflip_y: {str(fy).lower()}\n")
        f.write(f"transpose: {str(tr).lower()}\nrmse_m: {rmse:.4f}\noffset_m: {off:.4f}\n")
    print(f"\nclear winner saved to {OUT}")


if __name__ == "__main__":
    main()
