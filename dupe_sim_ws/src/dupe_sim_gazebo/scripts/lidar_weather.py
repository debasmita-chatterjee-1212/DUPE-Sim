#!/usr/bin/env python3
"""LiDAR weather model: turns Gazebo's ideal point cloud into what a real LiDAR would return.

Sits between the bridge and the robot:

  Gazebo -> /dupe_sim/ground_truth/<robot>/scan/points_ideal -> [this node] -> /<robot>/scan/points

Per point, with rain intensity r (0..1, from the scenario's rain events at the robot) and
ground wetness w (0..1, at the point):

  1. range noise (always): range += N(0, sigma), sigma = noise_sigma + noise_rain_k * r * range
  2. rain attenuation: return lost with p = 1 - exp(-extinction * r * range)
  3. wet ground: on terrain hits, a wet surface mirrors the beam away at shallow angles;
     return lost with p = w * wet_dropout_max * exp(-grazing_angle / wet_dropout_angle)
  4. rain clutter: a return replaced by a false echo from a raindrop near the sensor,
     p = clutter_prob * r, at a range uniform in [0.3, clutter_max_range]

Lost returns become "no return" (inf), like Gazebo's own misses; the cloud keeps its layout.
Randomness is seeded from (seed, time stamp): identical runs give identical clouds.

The default parameters are placeholders of plausible size (dry noise ~1 cm; heavy rain:
+10 cm noise at 20 m, ~18 % far returns lost, ~1 % clutter). Calibrate them against
published rain measurements before quoting absolute numbers; every term can be switched off.

Scenario section (all keys optional):
  lidar: {enabled: true, noise_sigma: 0.01, noise_rain_k: 0.005, extinction: 0.01,
          wet_dropout_max: 0.6, wet_dropout_angle_deg: 10, clutter_prob: 0.01,
          clutter_max_range: 3.0, seed: 1}
"""
import array
import csv

import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformListener

from terrain_model import HeightGrid, Weather

DEFAULTS = {"enabled": True, "noise_sigma": 0.01, "noise_rain_k": 0.005, "extinction": 0.01,
            "wet_dropout_max": 0.6, "wet_dropout_angle_deg": 10.0, "clutter_prob": 0.01,
            "clutter_max_range": 3.0, "seed": 1}
GROUND_TOL = 0.15   # a point within this height of the terrain counts as a terrain hit


def quat_to_rot(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def stamp_s(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


class LidarWeather(Node):
    def __init__(self):
        super().__init__("lidar_weather")
        self.declare_parameter("robot", "ugv_01")
        self.declare_parameter("scenario", "")
        self.declare_parameter("height_file", "")
        self.declare_parameter("log_file", "")
        robot = self.get_parameter("robot").value
        self.robot = robot

        scenario = {}
        path = self.get_parameter("scenario").value
        if path:
            with open(path) as f:
                scenario = yaml.safe_load(f) or {}
        self.p = dict(DEFAULTS, **(scenario.get("lidar") or {}))
        self.weather = Weather(scenario)
        self.grid = HeightGrid(self.get_parameter("height_file").value)

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.odom = []
        self.create_subscription(Odometry, f"/dupe_sim/ground_truth/{robot}/odom",
                                 self.on_odom, 50)
        self.pub = self.create_publisher(PointCloud2, f"/{robot}/scan/points",
                                         qos_profile_sensor_data)
        self.create_subscription(PointCloud2, f"/dupe_sim/ground_truth/{robot}/scan/points_ideal",
                                 self.on_cloud, qos_profile_sensor_data)

        self.log = None
        log_file = self.get_parameter("log_file").value
        if log_file:
            self.log_f = open(log_file, "w", newline="")
            self.log = csv.writer(self.log_f)
            self.log.writerow(["t", "rain", "returns_in", "lost_rain", "lost_wet_ground",
                               "clutter", "returns_out", "terrain_hits", "mean_wetness_hits"])
        self.n_clouds = 0
        on = "on" if self.p["enabled"] else "OFF (passing clouds through)"
        self.get_logger().info(
            f"LiDAR weather {on}; {len(self.weather.events)} rain events, height grid "
            f"{'loaded' if self.grid.valid else 'none (flat ground z = 0)'}; params {self.p}")

    # --- ground-truth pose ------------------------------------------------------------------
    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.odom.append((stamp_s(msg), np.array([p.x, p.y, p.z]),
                          np.array([q.x, q.y, q.z, q.w])))
        self.odom = self.odom[-200:]

    def pose_at(self, t):
        for (t0, p0, q0), (t1, p1, q1) in zip(reversed(self.odom[:-1]), reversed(self.odom[1:])):
            if t0 <= t <= t1:
                f = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
                q1 = q1 if np.dot(q0, q1) >= 0 else -q1
                q = (1 - f) * q0 + f * q1
                return (1 - f) * p0 + f * p1, q / np.linalg.norm(q)
        if self.odom and abs(self.odom[-1][0] - t) < 0.05:   # just ahead of the newest pose
            return self.odom[-1][1], self.odom[-1][2]
        return None

    # --- the model --------------------------------------------------------------------------
    def on_cloud(self, msg):
        if not self.p["enabled"]:
            self.pub.publish(msg)
            return
        t = stamp_s(msg)
        pose = self.pose_at(t)
        try:
            mount = self.tf.lookup_transform(f"{self.robot}/base_footprint",
                                             msg.header.frame_id, Time())
        except Exception:
            mount = None
        if pose is None or mount is None:
            self.pub.publish(msg)            # start-up (paused): nothing to degrade yet
            return

        names = {f.name: f.offset for f in msg.fields}
        dt = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3,
                       "offsets": [names["x"], names["y"], names["z"]],
                       "itemsize": msg.point_step})
        n = msg.width * msg.height
        buf = bytearray(msg.data)
        pts = np.frombuffer(buf, dtype=dt, count=n)          # writable view into buf
        xyz = np.column_stack([pts["x"], pts["y"], pts["z"]]).astype(np.float64)
        valid = np.all(np.isfinite(xyz), axis=1)
        idx = np.flatnonzero(valid)
        v = xyz[idx]
        rng0 = np.linalg.norm(v, axis=1)
        dirs = v / np.maximum(rng0, 1e-9)[:, None]

        # world frame: robot pose (ground truth) x lidar mount (TF)
        tr, rq = mount.transform.translation, mount.transform.rotation
        R_m = quat_to_rot(rq.x, rq.y, rq.z, rq.w)
        p_w, q_w = pose
        R_w = quat_to_rot(*q_w)
        R = R_w @ R_m
        origin = R_w @ np.array([tr.x, tr.y, tr.z]) + p_w
        world = (R @ v.T).T + origin
        dirs_w = (R @ dirs.T).T

        r = float(self.weather.rain(p_w[0], p_w[1], t))
        seed = (int(self.p["seed"]), msg.header.stamp.sec, msg.header.stamp.nanosec)
        g = np.random.default_rng(seed)
        P = self.p

        # 1. range noise
        sigma = P["noise_sigma"] + P["noise_rain_k"] * r * rng0
        rng = np.maximum(0.05, rng0 + g.normal(0.0, 1.0, len(rng0)) * sigma)

        # 2. rain attenuation
        lost_rain = g.random(len(rng0)) < 1.0 - np.exp(-P["extinction"] * r * rng0)

        # 3. wet ground at shallow angles
        h = self.grid.height(world[:, 0], world[:, 1])
        terrain = np.abs(world[:, 2] - h) < GROUND_TOL
        wet = self.weather.wetness(world[:, 0], world[:, 1], t) * terrain
        lost_wet = np.zeros(len(rng0), dtype=bool)
        if np.any(wet > 0):
            nrm = self.grid.normal(world[:, 0], world[:, 1])
            graze = np.arcsin(np.clip(np.abs(np.sum(dirs_w * nrm, axis=1)), 0.0, 1.0))
            p_wet = wet * P["wet_dropout_max"] * np.exp(
                -graze / np.radians(P["wet_dropout_angle_deg"]))
            lost_wet = (g.random(len(rng0)) < p_wet) & ~lost_rain

        # 4. clutter from raindrops near the sensor (replaces the return along the same beam)
        clutter = (g.random(len(rng0)) < P["clutter_prob"] * r) & ~lost_rain & ~lost_wet
        rng[clutter] = g.uniform(0.3, P["clutter_max_range"], int(clutter.sum()))

        out_xyz = dirs * rng[:, None]
        lost = lost_rain | lost_wet
        out_xyz[lost] = np.inf
        pts["x"][idx] = out_xyz[:, 0]
        pts["y"][idx] = out_xyz[:, 1]
        pts["z"][idx] = out_xyz[:, 2]

        out = PointCloud2()
        out.header, out.height, out.width = msg.header, msg.height, msg.width
        out.fields, out.is_bigendian = msg.fields, msg.is_bigendian
        out.point_step, out.row_step = msg.point_step, msg.row_step
        out.is_dense = False
        data = array.array("B")
        data.frombytes(buf)   # array.array: rclpy's fast path (bytes are checked one by one)
        out.data = data
        self.pub.publish(out)

        self.n_clouds += 1
        if self.log:
            self.log.writerow([f"{t:.3f}", f"{r:.3f}", len(rng0), int(lost_rain.sum()),
                               int(lost_wet.sum()), int(clutter.sum()),
                               int(len(rng0) - lost.sum()), int(terrain.sum()),
                               f"{float(wet[terrain].mean()) if terrain.any() else 0.0:.3f}"])
            if self.n_clouds % 20 == 0:
                self.log_f.flush()


def main():
    rclpy.init()
    node = LidarWeather()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise   # a real error; during shutdown rclpy can fail to take a last message
    finally:
        if node.log:
            node.log_f.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
