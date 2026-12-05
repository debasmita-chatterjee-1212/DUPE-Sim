#!/usr/bin/env python3
"""Does the LiDAR see the same ground the wheels drive on?

Gazebo builds the hilly terrain twice: a collision heightfield for physics (the wheels) and
a rendered heightmap for the GPU LiDAR (Ogre2, which warns that it crops the last row and
column). If the two disagree, every elevation map gets an error that has nothing to do with
weather. This node compares LiDAR ground returns with the true terrain height:

  1. each point cloud is put in the world frame with the ground-truth pose (interpolated to
     the cloud's time stamp) and the static lidar mount from TF;
  2. residual = point z - true terrain height at the point's x, y (same height grid and
     mapping as the terrain plugin);
  3. a least-squares fit splits the residual into a height offset, a horizontal shift and a
     scale (stretch) of the rendered terrain relative to the physics terrain.

Points that hit the robot's own body (a box around base_footprint) are removed first.

Run it next to a hilly-terrain run without agents (agents are not ground). A parked robot
isolates the rendering (no pose/time-stamp effects); a driving one adds them:

  terminal 1:  ros2 launch dupe_sim_gazebo sim.launch.py scenario:=none headless:=true   # parked
  terminal 2:  ros2 run dupe_sim_evaluation lidar_ground_check.py --duration 20

  terminal 1:  ros2 launch dupe_sim_gazebo sim.launch.py headless:=true                  # circle_climb
  terminal 2:  ros2 run dupe_sim_evaluation lidar_ground_check.py
"""
import argparse
import math
import os
import sys

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.join(get_package_prefix("dupe_sim_gazebo"), "lib", "dupe_sim_gazebo"))
from gen_heightmap import make_heightmap  # noqa: E402

MAPPING_FILE = os.path.expanduser("~/.dupe_sim/heightmap_mapping.yaml")


# --- terrain --------------------------------------------------------------------------------
class Terrain:
    """True terrain height; mirrors Heightmap::Height in TerrainDynamics.cc."""

    def __init__(self, px, seed, size_xy, size_z, mapping):
        # Prefer the exact grid the launch wrote for the plugin; else rebuild it from the seed.
        grid = os.path.expanduser(f"~/.dupe_sim/height_{px}_s{seed}.bin")
        if os.path.exists(grid):
            with open(grid, "rb") as f:
                n = int(np.frombuffer(f.read(4), "<i4")[0])
                size_xy = float(np.frombuffer(f.read(8), "<f8")[0])
                self.h = np.frombuffer(f.read(), "<f4").reshape(n, n).astype(float)
            px = n
        else:
            self.h = (make_heightmap(px, seed, 0.5, size_xy, 3.0).astype(float) / 255.0
                      * size_z)
        self.n = px
        spacing_n = px if mapping.get("spacing", "n") == "n" else px - 1
        self.spacing = size_xy / spacing_n
        self.flip_x = mapping.get("flip_x", False)
        self.flip_y = mapping.get("flip_y", True)
        self.transpose = mapping.get("transpose", False)
        self.half = self.spacing * (px - 1) / 2.0

    def height(self, x, y):
        n, h = self.n, self.h
        u = (x + self.half) / self.spacing
        v = (y + self.half) / self.spacing
        if self.flip_x:
            u = (n - 1) - u
        if self.flip_y:
            v = (n - 1) - v
        col, row = (v, u) if self.transpose else (u, v)
        col = np.clip(col, 0, n - 1 - 1e-9)
        row = np.clip(row, 0, n - 1 - 1e-9)
        c0, r0 = np.floor(col).astype(int), np.floor(row).astype(int)
        fc, fr = col - c0, row - r0
        return ((1 - fr) * ((1 - fc) * h[r0, c0] + fc * h[r0, c0 + 1])
                + fr * ((1 - fc) * h[r0 + 1, c0] + fc * h[r0 + 1, c0 + 1]))

    def gradient(self, x, y, d=0.1):
        gx = (self.height(x + d, y) - self.height(x - d, y)) / (2 * d)
        gy = (self.height(x, y + d) - self.height(x, y - d)) / (2 * d)
        return gx, gy


def fit_misalignment(x, y, res, gx, gy):
    """Least squares: res = dz - gx*dx - gy*dy - s*(gx*x + gy*y).

    A rendered feature that sits at physics position p appears at p + (dx, dy) + s*p, and the
    whole rendered surface is dz higher. Returns dz, dx, dy, s and the residual after the fit.
    """
    A = np.column_stack([np.ones_like(x), -gx, -gy, -(gx * x + gy * y)])
    coef, *_ = np.linalg.lstsq(A, res, rcond=None)
    return coef, res - A @ coef


# --- small pose helpers ---------------------------------------------------------------------
def quat_to_rot(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def nlerp(q0, q1, f):
    q1 = q1 if np.dot(q0, q1) >= 0 else -q1
    q = (1 - f) * q0 + f * q1
    return q / np.linalg.norm(q)


def stamp(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


# --- node -----------------------------------------------------------------------------------
class LidarGroundCheck(Node):
    def __init__(self, a, terrain):
        super().__init__("lidar_ground_check",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.a, self.terrain = a, terrain
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.odom = []          # (t, position, quaternion)
        self.rows = []          # per kept point: x, y, z, residual, range
        self.rejected = 0
        self.self_hits = 0
        self.clouds = 0
        self.t_first = None
        self.done = False
        self.create_subscription(Odometry, f"/dupe_sim/ground_truth/{a.robot}/odom",
                                 self.on_odom, 50)
        self.topic = a.topic or f"/{a.robot}/scan/points"
        self.create_subscription(PointCloud2, self.topic, self.on_cloud, qos_profile_sensor_data)
        self.get_logger().info(f"waiting for {self.topic} and ground truth; collecting "
                               f"{a.duration:.0f} s of sim time from t = {a.start:.0f} s")

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.odom.append((stamp(msg), np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w])))
        self.odom = self.odom[-500:]

    def pose_at(self, t):
        """Ground-truth pose interpolated to time t (None if not bracketed closely)."""
        for (t0, p0, q0), (t1, p1, q1) in zip(self.odom, self.odom[1:]):
            if t0 <= t <= t1 and t1 - t0 < 0.1:
                f = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
                return (1 - f) * p0 + f * p1, nlerp(q0, q1, f)
        return None

    def on_cloud(self, msg):
        if self.done:
            return
        t = stamp(msg)
        if t <= max(0.5, self.a.start):
            return                      # still paused / settling, or before --start
        pose = self.pose_at(t)
        if pose is None:
            return
        try:
            tf = self.tf.lookup_transform(f"{self.a.robot}/base_footprint", msg.header.frame_id,
                                          rclpy.time.Time())
        except Exception:  # static TF not received yet
            return
        tr, rq = tf.transform.translation, tf.transform.rotation
        R_mount = quat_to_rot((rq.x, rq.y, rq.z, rq.w))
        t_mount = np.array([tr.x, tr.y, tr.z])

        pts = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
        pts = pts[np.all(np.isfinite(pts), axis=1)].astype(float)
        rng = np.linalg.norm(pts, axis=1)
        keep = (rng > 0.3) & (rng < self.a.max_range)
        pts, rng = pts[keep], rng[keep]
        base = (R_mount @ pts.T + t_mount[:, None]).T          # robot (base_footprint) frame
        own = ((np.abs(base[:, 0]) < self.a.body_x) & (np.abs(base[:, 1]) < self.a.body_y)
               & (base[:, 2] < 0.6))                           # hits on the robot itself
        self.self_hits += int(np.sum(own))
        base, rng = base[~own], rng[~own]
        p_world, q_world = pose
        w = (quat_to_rot(q_world) @ base.T).T + p_world
        lim = self.terrain.half - 0.5
        inside = (np.abs(w[:, 0]) < lim) & (np.abs(w[:, 1]) < lim)
        w, rng = w[inside], rng[inside]
        res = w[:, 2] - self.terrain.height(w[:, 0], w[:, 1])
        ground = np.abs(res) < 0.5          # not the robot, not an obstacle
        self.rejected += int(np.sum(~ground))
        self.rows.append(np.column_stack([w[ground], res[ground], rng[ground]]))
        self.clouds += 1
        if self.t_first is None:
            self.t_first = t
            self.get_logger().info("receiving clouds")
        if t - self.t_first >= self.a.duration:
            self.done = True


def report(node, terrain):
    if not node.rows:
        print("no ground returns collected: is the robot on the hilly terrain and the LiDAR "
              "bridge running?")
        return
    d = np.vstack(node.rows)
    x, y, z, res, rng = d.T
    rmse = math.sqrt(np.mean(res ** 2))
    print(f"\nclouds: {node.clouds}   ground points: {len(res)}   "
          f"own-body hits removed: {node.self_hits}   non-ground rejected: {node.rejected}")
    print(f"residual (LiDAR z - true terrain z): mean {np.mean(res) * 100:+.2f} cm, "
          f"RMSE {rmse * 100:.2f} cm, 95th / 99.9th pct |res| "
          f"{np.percentile(np.abs(res), 95) * 100:.2f} / {np.percentile(np.abs(res), 99.9) * 100:.1f} cm")
    print("\n range m   points   mean cm   RMSE cm")
    for lo, hi in ((0, 2), (2, 5), (5, 10), (10, 15), (15, 20)):
        m = (rng >= lo) & (rng < hi)
        if m.sum() > 50:
            print(f"  {lo:2d}-{hi:<2d}  {m.sum():8d}  {np.mean(res[m]) * 100:+8.2f}  "
                  f"{math.sqrt(np.mean(res[m] ** 2)) * 100:8.2f}")

    gx, gy = terrain.gradient(x, y)
    (dz, dx, dy, s), after = fit_misalignment(x, y, res, gx, gy)
    print("\nrendered terrain (LiDAR) relative to physics terrain (wheels), fitted:")
    print(f"  height offset    {dz * 100:+.2f} cm")
    print(f"  horizontal shift {dx * 100:+.2f} cm in x, {dy * 100:+.2f} cm in y")
    print(f"  scale            {s * 1e3:+.3f} per mille  (= {s * terrain.half * 100:+.1f} cm "
          f"at the map edge)")
    print(f"  RMSE after removing these: {math.sqrt(np.mean(after ** 2)) * 100:.2f} cm")

    worst_xy = max(abs(dx), abs(dy)) + abs(s) * terrain.half
    # Known floor (Week 7a, 2026-11-29): rendering spreads the grid over size/(N-1), physics
    # over size/N -> scale ~1.9 per mille (6 cm at the map edge); RMSE ~1-1.5 cm, 3 cm at 20 m.
    ok = rmse < 0.03 and worst_xy < 0.10 and abs(dz) < 0.02
    print("\nverdict: " + ("OK: LiDAR and wheels see the same ground (RMSE < 3 cm; the ~1.9 per "
                           "mille rendering stretch is the known floor)." if ok else
          "MISMATCH: the LiDAR's ground differs from the physics ground (or this is a degraded "
          "cloud: rain noise is expected to fail this test)."))
    if not ok and math.sqrt(np.mean(after ** 2)) < 0.5 * rmse:
        print("  (the fit explains most of it, so it can be corrected in the height grid)")


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--robot", default="ugv_01")
    p.add_argument("--duration", type=float, default=30.0, help="sim seconds of clouds to use")
    p.add_argument("--start", type=float, default=0.0, help="ignore clouds before this sim time")
    p.add_argument("--topic", default="", help="cloud topic (default /<robot>/scan/points; the "
                   "ideal cloud is /dupe_sim/ground_truth/<robot>/scan/points_ideal)")
    p.add_argument("--max-range", type=float, default=19.5)
    p.add_argument("--body-x", type=float, default=0.6, help="half-length of the own-body box (m)")
    p.add_argument("--body-y", type=float, default=0.45, help="half-width of the own-body box (m)")
    p.add_argument("--px", type=int, default=513)
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--size-xy", type=float, default=64.0)
    p.add_argument("--size-z", type=float, default=3.0)
    a = p.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    mapping = {}
    if os.path.exists(MAPPING_FILE):
        with open(MAPPING_FILE) as f:
            mapping = yaml.safe_load(f) or {}
    terrain = Terrain(a.px, a.seed, a.size_xy, a.size_z, mapping)

    rclpy.init()
    node = LidarGroundCheck(a, terrain)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        print("\ninterrupted: reporting what was collected")
    report(node, terrain)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
