#!/usr/bin/env python3
"""The robot's own 2.5D elevation map, from its own sensors only (no ground truth).

Pose: wheel-inertial odometry (WIO). Heading from integrating the IMU gyro's yaw rate
(heading_source:=gyro, default; wheel yaw rate is fooled by sideways slip on hills, measured
2.3 m drift in 60 s dry), roll and pitch from the IMU orientation (gravity makes them
observable), position by integrating the wheel speed along the 3D heading:
dp = R(roll, pitch, yaw) * [v dt, 0, 0]. Note: Gazebo's IMU has no noise configured yet, so
the gyro heading is optimistic (a real MEMS gyro drifts ~0.5-1 deg/min).
The map frame is the robot's pose at start-up (t >= init_time, robot settled).

Height correction (contact constraint): the chassis tilt is not exactly the slope of the
path (caster and wheels settle differently on rough ground; measured 2-6 deg nose-up on the
hills), so integrating speed x tilt drifts in height (~5 % of the distance, always the same
way). The robot stands on ground it has already mapped (it scanned it before driving onto
it), so each scan the height estimate is pulled towards the mapped ground under the wheels:
z_offset += z_contact_gain * (median mapped height within footprint_r - z). Uses the robot's
own map only; map errors still feed back into the pose.
z_correction:=footprint (default) uses the median of confident cells within footprint_r;
z_correction:=plane fits a plane to the cells within plane_r (1.5 m) instead (offline it was
worse on these bumpy hills: a plane extrapolates badly; kept as an option). Every scan's correction is
logged to <snapshot_dir>/wio.csv for wio_diag.py.
If no confident cell is within footprint_r (the LiDAR cannot see the ground within ~1.3-2 m:
its low beams hit the chassis), a plane fitted to cells within fallback_r (0.9 m) is used.

localization:=truth (benchmark control condition, "oracle localisation"): the pose comes from
Gazebo's ground-truth odometry instead of WIO, with the same map frame (the robot's pose at
init_time); height corrections, tilt learning and registration are switched off. Mapping,
tracking and planning are unchanged, so comparing wio and truth runs separates failures of
localisation from failures of perception and planning.

Map calibration (conformal.MapConformal): an online scale c from the normalised innovations of
re-observed cells; published as the extra field sigma_cal = sqrt(c^2 (var + r) - r) (>= sigma) on
/<robot>/elevation_map, logged in reg.csv (calib) and stored in snapshots (calib, calib_r).

Horizontal scan-to-map registration (register_xy, default on): the scan's height residuals
against the older part of the map, regressed on the map gradient, give a small (dx, dy)
correction per scan. Wheel odometry over-counts distance when the wheels slip (wet mud and
grass in rain); the LiDAR sees how far the terrain really moved. Up to register_xy_iters
Gauss-Newton steps per scan. The corrections along the heading also update a wheel-slip
estimate (true / wheel speed, slip_learn) that scales the odometry, so a slipping or stuck
robot keeps a sane pose over flat stretches where registration has nothing to match.

Scan-to-map height registration (register_z, default on): before a scan is fused, its
points are compared with the confident cells already in the map (typically hundreds, mostly
metres away, mapped earlier from other poses); the median height difference is the robot's
current height error and is removed (register_gain per scan) from the scan and the pose.
This keeps the map consistent with itself, so an error made in a hard stretch (descent in
the blind zone) is not frozen into the map and copied back by the contact correction.

Tilt offset: on the hills the robot travels ~2.7 deg lower than its chassis x axis points
(measured on the dry calibration drive, ground-truth log 2026-11-29; scatter +-2 deg), so
the motion direction uses pitch + pitch_offset, while the LiDAR projection keeps the real
chassis attitude (it is bolted to the chassis). The offset starts at pitch_offset_deg (like
calibrating wheel odometry on a test course) and is refined online every pitch_offset_window
metres from the height corrections (pitch_offset_learn).

Map: a fixed grid around that origin (default 64 m x 64 m, 0.2 m cells). Each cell keeps a
height estimate mu and variance var, fused per scan with a 1D Kalman update:
  - the scan's points in a cell are averaged; measurement variance
    sigma_m^2 = (meas_sigma0 + meas_sigma_k * range)^2;
  - a confident cell (var < gate_var) rejects a measurement more than 4 sigma away
    (raindrop clutter, single outliers); 3 rejections in a row reset the cell (the ground
    really changed, or an obstacle arrived);
  - var grows by process_q per scan, so old cells slowly lose confidence.
The variance only knows about sensor noise, not about pose drift: whether it covers the real
error is exactly what the Week 8 evaluator measures.

Topics (robot side):
  in:  /<robot>/scan/points, /<robot>/odom (twist only), /<robot>/imu (orientation)
  out: /<robot>/elevation_map (PointCloud2: x y z = cell centre & height, plus sigma),
       TF <robot>/base_footprint -> <robot>/emap (the map frame, for RViz)
Snapshots for the evaluator: <snapshot_dir>/t_<sim s>.npz every snapshot_period s.
"""
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from conformal import MapConformal  # noqa: E402


def rot(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def quat_to_rot(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_to_quat(R):
    """Rotation matrix -> (x, y, z, w), numerically safe for any rotation."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = 2.0 * math.sqrt(tr + 1.0)
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(max(1e-12, 1.0 + R[i, i] - R[j, j] - R[k, k]))
    q = [0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    return (q[0], q[1], q[2], (R[k, j] - R[j, k]) / s)


def roll_pitch(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    return roll, pitch


def stamp_s(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


class ElevationMapper(Node):
    def __init__(self):
        super().__init__("elevation_mapper")
        P = {"robot": "ugv_01", "resolution": 0.2, "size": 64.0, "max_range": 19.5,
             "meas_sigma0": 0.02, "meas_sigma_k": 0.003, "gate_var": 0.05 ** 2,
             "process_q": 1e-6, "init_time": 1.0, "body_x": 0.6, "body_y": 0.45,
             "publish_period": 1.0, "snapshot_period": 5.0, "snapshot_dir": "",
             "z_contact_gain": 0.3, "footprint_r": 0.4, "footprint_min_cells": 3,
             "heading_source": "gyro", "z_correction": "footprint", "plane_r": 1.5,
             "plane_min_cells": 8, "fallback_r": 0.9,
             "pitch_offset_deg": 2.7, "pitch_offset_learn": True,
             "pitch_offset_eta": 0.3, "pitch_offset_window": 1.0, "pitch_offset_max_deg": 8.0,
             "register_z": True, "register_gain": 0.5, "register_min_cells": 30,
             "register_max_step": 0.25, "localization": "wio",
             "register_xy": True, "register_xy_gain": 0.5, "register_xy_max_step": 0.15,
             "register_xy_iters": 3,
             "slip_learn": True, "slip_window": 0.3, "slip_eta": 0.5, "slip_min": 0.05,
             "slip_max": 1.2,
             "register_xy_min_cells": 80, "register_xy_min_age": 2.0,
             "register_xy_min_grad": 0.03,
             "calib_alpha": 0.05, "calib_eta": 0.05, "calib_min_age": 2.0}
        for k, v in P.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in P}
        r = self.p["robot"]
        self.robot = r
        self.truth = self.p["localization"] == "truth"
        if self.p["localization"] not in ("wio", "truth"):
            raise ValueError("localization must be 'wio' or 'truth'")
        if self.truth:                    # oracle pose: no corrections needed (or wanted)
            self.p["pitch_offset_learn"] = False
            self.p["register_z"] = False
            self.p["register_xy"] = False
        self.gt_hist = []                 # (t, x, y, z, yaw) world frame, truth mode only
        self.gt0 = None                   # world pose of the map origin (truth mode)

        n = int(round(self.p["size"] / self.p["resolution"]))
        self.n = n
        self.half = 0.5 * n * self.p["resolution"]
        self.mu = np.zeros(n * n)
        self.var = np.full(n * n, np.inf)
        self.nobs = np.zeros(n * n, dtype=np.int32)
        self.outl = np.zeros(n * n, dtype=np.int8)
        self.tfirst = np.full(n * n, np.inf, dtype=np.float32)   # sim time a cell was first seen
        self.t_now = 0.0
        self.mcal = MapConformal(self.p["calib_alpha"], self.p["calib_eta"])
        self.slip = 1.0                 # estimated true / wheel speed along the heading
        self.wdist = 0.0                # wheel-odometry distance (signed), raw
        self.slip_acc_c = 0.0           # registration correction along the heading (window)
        self.slip_acc_w = 0.0           # slip-scaled wheel distance over the same scans
        self.wdist_last = None

        # wheel-inertial odometry state. Everything is keyed by message time stamps, not by
        # arrival order: messages reach this node in bursts (a scan takes tens of ms to
        # process), so "the latest IMU" can be tens of ms off the time a scan or odometry
        # sample belongs to; on rough ground the chassis rocks fast enough for that to matter.
        self.imu_hist = []                # (t, roll, pitch, yaw_gyro) at IMU stamps
        self.yaw_gyro = 0.0               # heading integrated from the gyro
        self.psi_dot_prev = 0.0
        self.imu_gaps, self.imu_gap_s = 0, 0.0    # missed-IMU diagnostics (reg.csv)
        self.t_imu = None
        self.odom_q = []                  # (t, v, w) waiting for IMU data at their stamp
        self.cloud_q = []                 # scans waiting for pose data at their stamp
        self.pose = None                  # x, y, z, yaw_wheel (map frame)
        self.yaw0 = 0.0                   # gyro heading at the map origin
        self.t_last = None
        self.init_t = None
        self.hist = []                    # (t, x, y, z) at odometry stamps
        self.z_off = 0.0                  # height correction from the contact constraint
        self.yaw_prev = 0.0
        self.pitch_off = math.radians(self.p["pitch_offset_deg"])
        self.dist = 0.0                   # horizontal distance driven (m)
        self.dist_corr = None             # distance at the last height correction
        self.gap_left = 0.0               # gap left after the last correction
        self.acc_e, self.acc_d = 0.0, 0.0
        self.reg_since = 0.0              # registration height shifts since the last correction

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.tf_pub = TransformBroadcaster(self)
        # IMU: a deep queue. With the sensor-data default (depth 5) every scan callback longer
        # than 50 ms (registration on a slow machine) dropped 100 Hz IMU messages, and the
        # heading lost the rotation during the gap (mission 'hills' run 18: 25 deg, 4 m drift).
        imu_qos = QoSProfile(depth=2000, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Imu, f"/{r}/imu", self.on_imu, imu_qos)
        self.create_subscription(Odometry, f"/{r}/odom", self.on_odom, 50)
        self.create_subscription(PointCloud2, f"/{r}/scan/points", self.on_cloud,
                                 qos_profile_sensor_data)
        if self.truth:
            self.create_subscription(Odometry, f"/dupe_sim/ground_truth/{r}/odom",
                                     self.on_gt, 50)
        self.pub = self.create_publisher(PointCloud2, f"/{r}/elevation_map", 1)
        self.last_pub = -1e9
        self.last_snap = -1e9
        self.diag = None
        self.reg_log = None
        if self.p["snapshot_dir"]:
            os.makedirs(self.p["snapshot_dir"], exist_ok=True)
            self.diag = open(os.path.join(self.p["snapshot_dir"], "wio.csv"), "w")
            self.diag.write("t,x,y,z,z_raw,z_off,corrected,ground,n_cells,dz,roll,pitch,yaw,pitch_off\n")
            self.reg_log = open(os.path.join(self.p["snapshot_dir"], "reg.csv"), "w")
            self.reg_log.write("t,dz,cells,dx,dy,cells_xy,slip,calib,imu_gaps,imu_gap_s\n")
        if self.p["snapshot_dir"]:
            with open(os.path.join(self.p["snapshot_dir"], "meta.txt"), "w") as f:
                f.write(f"localization={self.p['localization']}\n")
        self.get_logger().info(f"elevation map {n}x{n} cells of {self.p['resolution']} m; "
                               f"pose from {'GROUND TRUTH (oracle)' if self.truth else 'WIO'}; "
                               f"snapshots -> {self.p['snapshot_dir'] or 'off'}")

    # --- oracle localisation (benchmark control condition) ------------------------------------
    def on_gt(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        p = msg.pose.pose.position
        t = stamp_s(msg)
        if self.gt_hist:
            if t <= self.gt_hist[-1][0]:
                return
            yaw = self.gt_hist[-1][4] + math.atan2(math.sin(yaw - self.gt_hist[-1][4]),
                                                   math.cos(yaw - self.gt_hist[-1][4]))
        self.gt_hist.append((t, p.x, p.y, p.z, yaw))
        self.gt_hist = self.gt_hist[-500:]
        self.advance()

    def gt_at(self, t):
        """True (x, y, z, yaw) at time t in the map frame, or None if not covered yet."""
        h = self.gt_hist
        if not h or t > h[-1][0] + 0.005 or t < h[0][0]:
            return None
        if t >= h[-1][0]:
            v = h[-1][1:]
        else:
            v = None
            for a, b in zip(reversed(h[:-1]), reversed(h[1:])):
                if a[0] <= t <= b[0]:
                    f = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
                    v = tuple((1 - f) * a[i] + f * b[i] for i in (1, 2, 3, 4))
                    break
            if v is None:
                return None
        if self.gt0 is None:
            return v                                  # world frame (origin not set yet)
        x0, y0, z0, yaw0 = self.gt0
        c, s = math.cos(yaw0), math.sin(yaw0)
        dx, dy = v[0] - x0, v[1] - y0
        return (c * dx + s * dy, -s * dx + c * dy, v[2] - z0, v[3] - yaw0)

    # --- wheel-inertial odometry -------------------------------------------------------------
    def on_imu(self, msg):
        roll, pitch = roll_pitch(msg.orientation)
        t = stamp_s(msg)
        if self.t_imu is not None:
            if t <= self.t_imu:
                return
            # body rates -> yaw rate (ZYX Euler): psi_dot = (q sin(phi) + r cos(phi)) / cos(theta)
            w = msg.angular_velocity
            psi_dot = (w.y * math.sin(roll) + w.z * math.cos(roll)) / max(0.2, math.cos(pitch))
            gap = t - self.t_imu
            if gap < 0.1:
                self.yaw_gyro += psi_dot * gap
            elif gap < 1.0:
                # missed messages: integrate across the gap (trapezoid with the last rate)
                # instead of losing the rotation, and count it
                self.yaw_gyro += 0.5 * (psi_dot + self.psi_dot_prev) * gap
            else:
                self.get_logger().warn(f"IMU gap of {gap:.1f} s: heading not integrated")
            if gap > 0.025:                       # > 2.5 samples at 100 Hz
                self.imu_gaps += 1
                self.imu_gap_s += gap
            self.psi_dot_prev = psi_dot
        self.t_imu = t
        self.imu_hist.append((t, roll, pitch, self.yaw_gyro))
        self.imu_hist = self.imu_hist[-500:]
        self.advance()

    def att_at(self, t):
        """IMU roll, pitch, gyro yaw interpolated to time t (None if not covered yet)."""
        h = self.imu_hist
        if not h or t > h[-1][0] + 0.005 or t < h[0][0]:
            return None
        if t >= h[-1][0]:
            return h[-1][1:]
        for a, b in zip(reversed(h[:-1]), reversed(h[1:])):
            if a[0] <= t <= b[0]:
                f = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
                return tuple((1 - f) * a[i] + f * b[i] for i in (1, 2, 3))
        return None

    def on_odom(self, msg):
        self.odom_q.append((stamp_s(msg), msg.twist.twist.linear.x, msg.twist.twist.angular.z))
        self.advance()

    def advance(self):
        """Integrate queued odometry whose IMU data has arrived, then map queued scans."""
        while self.odom_q:
            t, v, w = self.odom_q[0]
            att = self.att_at(t)
            if att is None:
                if self.t_imu is not None and self.t_imu - t > 0.5:
                    self.odom_q.pop(0)          # IMU gap: skip rather than stall
                    continue
                if len(self.odom_q) > 50:       # no IMU at all for 1 s: fall back
                    att = self.imu_hist[-1][1:] if self.imu_hist else (0.0, 0.0, 0.0)
                else:
                    break
            if self.truth and self.gt_at(t) is None:
                if self.gt_hist and self.gt_hist[-1][0] - t > 0.5:
                    self.odom_q.pop(0)          # ground-truth gap: skip
                    continue
                break
            self.odom_q.pop(0)
            roll, pitch, yaw_g = att
            if self.pose is None:
                if t < self.p["init_time"]:
                    continue
                if self.truth:
                    self.gt0 = self.gt_at(t)
                self.pose = [0.0, 0.0, 0.0, 0.0]
                self.yaw0 = yaw_g
                self.init_t = t
                self.t_last = t
                self.yaw_prev = 0.0
                self.get_logger().info(f"map origin = robot pose at t = {t:.2f} s")
            elif self.truth:
                x, y, z, yaw_t = self.gt_at(t)
                self.dist += math.hypot(x - self.pose[0], y - self.pose[1])
                self.pose = [x, y, z, yaw_t]
                self.t_last = t
            else:
                dt = t - self.t_last
                if dt <= 0.0:
                    continue
                dt = min(dt, 0.1)
                x, y, z, yaw_w = self.pose
                yaw_w += w * dt
                yaw = (yaw_g - self.yaw0) if self.p["heading_source"] == "gyro" else yaw_w
                yaw_mid = 0.5 * (yaw + self.yaw_prev)
                # motion direction: chassis pitch + learned offset (see docstring)
                self.wdist += v * dt
                # wheel speed scaled by the slip estimate (LiDAR-observed / wheel speed)
                d = rot(roll, pitch + self.pitch_off, yaw_mid) @ np.array([v * self.slip * dt,
                                                                           0.0, 0.0])
                self.pose = [x + d[0], y + d[1], z + d[2], yaw_w]
                self.dist += math.hypot(d[0], d[1])
                self.yaw_prev = yaw
                self.t_last = t
            self.hist.append((t, *self.pose[:3]))
            self.hist = self.hist[-300:]
        self.process_clouds()

    def pose_at(self, t):
        """(x, y, z, yaw, roll, pitch) at time t: position from the odometry history, attitude
        from the IMU history at exactly t; height includes the contact correction."""
        h = self.hist
        att = self.att_at(t)
        if att is None or not h:
            return None
        pos = None
        for a, b in zip(reversed(h[:-1]), reversed(h[1:])):
            if a[0] <= t <= b[0]:
                f = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
                pos = [(1 - f) * a[i] + f * b[i] for i in (1, 2, 3)]
                break
        if pos is None:
            return None
        roll, pitch, yaw_g = att
        yaw = (yaw_g - self.yaw0) if self.p["heading_source"] == "gyro" else self.pose[3]
        if self.truth:
            g = self.gt_at(t)
            if g is None:
                return None
            yaw = g[3]
        return [pos[0], pos[1], pos[2] + self.z_off, yaw, roll, pitch]

    def on_cloud(self, msg):
        self.cloud_q.append(msg)
        if len(self.cloud_q) > 10:                # far behind: drop the oldest
            self.cloud_q.pop(0)
        self.advance()

    def process_clouds(self):
        while self.cloud_q and self.pose is not None:
            t = stamp_s(self.cloud_q[0])
            if self.hist and t < self.hist[0][0]:
                self.cloud_q.pop(0)               # older than the pose history: drop
                continue
            if not self.hist or t > self.hist[-1][0]:
                break                             # pose for this scan not known yet
            msg = self.cloud_q.pop(0)
            pose = self.pose_at(t)
            if pose is not None:
                self.map_cloud(msg, t, pose)

    # --- mapping --------------------------------------------------------------------------------
    def map_cloud(self, msg, t, pose):
        try:
            m = self.tf.lookup_transform(f"{self.robot}/base_footprint", msg.header.frame_id,
                                         Time())
        except Exception:
            return
        tr, rq = m.transform.translation, m.transform.rotation
        pts = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
        pts = pts[np.all(np.isfinite(pts), axis=1)].astype(np.float64)
        rng = np.linalg.norm(pts, axis=1)
        keep = (rng > 0.3) & (rng < self.p["max_range"])
        pts, rng = pts[keep], rng[keep]
        base = (quat_to_rot(rq.x, rq.y, rq.z, rq.w) @ pts.T).T + np.array([tr.x, tr.y, tr.z])
        own = ((np.abs(base[:, 0]) < self.p["body_x"]) & (np.abs(base[:, 1]) < self.p["body_y"])
               & (base[:, 2] < 0.6))
        base, rng = base[~own], rng[~own]
        ground, n_cells, dz = None, 0, 0.0
        if self.p["z_contact_gain"] > 0 and not self.truth:
            if self.p["z_correction"] == "plane":
                ground, n_cells = self.ground_plane(pose[0], pose[1])
            else:
                ground, n_cells = self.ground_under(pose[0], pose[1])
            if ground is None and self.p["fallback_r"] > self.p["footprint_r"]:
                ground, n_cells = self.ground_plane(pose[0], pose[1], self.p["fallback_r"], 6, 0.15)
            if ground is not None:
                gap = ground - pose[2]
                self.learn_pitch_offset(gap)
                dz = self.p["z_contact_gain"] * gap
                self.z_off += dz
                pose[2] += dz
                self.gap_left = gap - dz
        if self.diag:
            self.diag.write(f"{t:.3f},{pose[0]:.4f},{pose[1]:.4f},{pose[2]:.4f},"
                            f"{pose[2] - self.z_off:.4f},{self.z_off:.4f},{int(ground is not None)},"
                            f"{ground if ground is not None else float('nan'):.4f},{n_cells},"
                            f"{dz:.5f},{pose[4]:.5f},{pose[5]:.5f},{pose[3]:.5f},{self.pitch_off:.5f}\n")
        x, y, z, yaw, roll, pitch = pose
        w = (rot(roll, pitch, yaw) @ base.T).T + np.array([x, y, z])
        self.t_now = t
        reg_dx, reg_dy, reg_nxy, along_ok = 0.0, 0.0, 0, False
        if self.p["register_xy"]:
            hd = (math.cos(pose[3]), math.sin(pose[3]))
            for _ in range(self.p["register_xy_iters"]):
                sx, sy, reg_nxy, ok_h = self.register_xy(w, hd)
                along_ok = along_ok or ok_h
                if not (sx or sy):
                    break
                w[:, 0] += sx
                w[:, 1] += sy
                reg_dx += sx
                reg_dy += sy
                if math.hypot(sx, sy) < 0.005:
                    break
            if self.p["slip_learn"]:
                self.learn_slip(reg_dx * hd[0] + reg_dy * hd[1], along_ok)
            if reg_dx or reg_dy:
                pose[0] += reg_dx
                pose[1] += reg_dy
                self.pose[0] += reg_dx
                self.pose[1] += reg_dy
                self.hist = [(h[0], h[1] + reg_dx, h[2] + reg_dy, h[3]) for h in self.hist]
        reg_dz, reg_n = 0.0, 0
        if self.p["register_z"]:
            reg_dz, reg_n = self.register_z(w)
            if reg_n:
                w[:, 2] += reg_dz
                self.z_off += reg_dz
                pose[2] += reg_dz
                self.reg_since += reg_dz
        if self.reg_log:
            self.reg_log.write(f"{t:.3f},{reg_dz:.5f},{reg_n},{reg_dx:.5f},{reg_dy:.5f},{reg_nxy},"
                               f"{self.slip:.4f},{self.mcal.c:.3f},{self.imu_gaps},"
                               f"{self.imu_gap_s:.2f}\n")
        self.fuse(w, rng)
        self.broadcast(msg.header.stamp, pose)
        if t - self.last_pub >= self.p["publish_period"]:
            self.publish(msg.header.stamp)
            self.last_pub = t
        if self.p["snapshot_dir"] and t - self.last_snap >= self.p["snapshot_period"]:
            self.snapshot(t, pose)
            self.last_snap = t

    def learn_pitch_offset(self, gap):
        """The height the integration added since the last correction, compared with the map,
        tells how wrong the motion direction is: angle error ~ -innovation / distance."""
        if self.dist_corr is not None:
            # registration shifts since the last correction are corrections too: add them
            # back so only the integration's own error is attributed to the tilt offset
            self.acc_e += gap - self.gap_left + self.reg_since
            self.acc_d += self.dist - self.dist_corr
        self.reg_since = 0.0
        self.dist_corr = self.dist
        if not self.p["pitch_offset_learn"] or self.acc_d < self.p["pitch_offset_window"]:
            return
        rate = self.acc_e / self.acc_d          # m of height error per m driven (+ = too low)
        if abs(rate) < 0.2:                     # skip windows spoiled by map seams
            lim = math.radians(self.p["pitch_offset_max_deg"])
            self.pitch_off = max(-lim, min(lim, self.pitch_off - self.p["pitch_offset_eta"] * rate))
        self.acc_e, self.acc_d = 0.0, 0.0

    def ground_under(self, x, y):
        """Median mapped height of confident cells within footprint_r of (x, y), or None."""
        res, n, half, rad = self.p["resolution"], self.n, self.half, self.p["footprint_r"]
        k = int(math.ceil(rad / res))
        ix, iy = int((x + half) / res), int((y + half) / res)
        i0, i1, j0, j1 = max(0, ix - k), min(n, ix + k + 1), max(0, iy - k), min(n, iy + k + 1)
        if i0 >= i1 or j0 >= j1:
            return None, 0
        jj, ii = np.mgrid[j0:j1, i0:i1]
        near = np.hypot((ii + 0.5) * res - half - x, (jj + 0.5) * res - half - y) <= rad
        lin = (jj * n + ii)[near]
        ok = np.isfinite(self.var[lin]) & (self.var[lin] < 0.1 ** 2) & (self.nobs[lin] >= 2)
        if ok.sum() < self.p["footprint_min_cells"]:
            return None, int(ok.sum())
        return float(np.median(self.mu[lin[ok]])), int(ok.sum())

    def ground_plane(self, x, y, rad=None, min_cells=None, min_spread=0.25):
        """Height under (x, y) from a plane fitted to confident cells within rad."""
        res, n, half = self.p["resolution"], self.n, self.half
        rad = rad or self.p["plane_r"]
        min_cells = min_cells or self.p["plane_min_cells"]
        k = int(math.ceil(rad / res))
        ix, iy = int((x + half) / res), int((y + half) / res)
        i0, i1, j0, j1 = max(0, ix - k), min(n, ix + k + 1), max(0, iy - k), min(n, iy + k + 1)
        if i0 >= i1 or j0 >= j1:
            return None, 0
        jj, ii = np.mgrid[j0:j1, i0:i1]
        dx = (ii + 0.5) * res - half - x
        dy = (jj + 0.5) * res - half - y
        near = np.hypot(dx, dy) <= rad
        lin = (jj * n + ii)[near]
        ok = np.isfinite(self.var[lin]) & (self.var[lin] < 0.1 ** 2) & (self.nobs[lin] >= 2)
        m = int(ok.sum())
        if m < min_cells:
            return None, m
        ddx, ddy, z = dx[near][ok], dy[near][ok], self.mu[lin[ok]]
        # the cells must surround the point somewhat, or the plane only extrapolates
        if np.std(ddx) < min_spread or np.std(ddy) < min_spread:
            return None, m
        A = np.column_stack([np.ones(m), ddx, ddy])
        w = 1.0 / np.sqrt(self.var[lin[ok]])
        coef, *_ = np.linalg.lstsq(A * w[:, None], z * w, rcond=None)
        # robust: refit without cells far off the plane (an obstacle, a seam)
        r = z - A @ coef
        keep = np.abs(r) < max(0.05, 3 * np.median(np.abs(r)) * 1.4826)
        if keep.sum() >= min_cells:
            coef, *_ = np.linalg.lstsq(A[keep] * w[keep, None], z[keep] * w[keep], rcond=None)
        return float(coef[0]), m

    def register_z(self, w):
        """Vertical scan-to-map alignment: median (scan height - map height) over confident
        cells hit by this scan. Returns the height step to apply and the number of cells."""
        res, n, half = self.p["resolution"], self.n, self.half
        ix = np.floor((w[:, 0] + half) / res).astype(np.int64)
        iy = np.floor((w[:, 1] + half) / res).astype(np.int64)
        ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        lin = iy[ok] * n + ix[ok]
        if lin.size == 0:
            return 0.0, 0
        cnt = np.bincount(lin, minlength=n * n)
        hit = np.flatnonzero(cnt)
        good = (np.isfinite(self.var[hit]) & (self.var[hit] < self.p["gate_var"])
                & (self.nobs[hit] >= 3))
        if good.sum() < self.p["register_min_cells"]:
            return 0.0, int(good.sum())
        cells = hit[good]
        zbar = np.bincount(lin, weights=w[ok, 2], minlength=n * n)[cells] / cnt[cells]
        d = zbar - self.mu[cells]
        step = -float(np.median(d))
        lim = self.p["register_max_step"]
        return self.p["register_gain"] * max(-lim, min(lim, step)), int(good.sum())

    def learn_slip(self, along, observed):
        """Wheel slip estimate. Between scans the odometry moved the robot slip * wheel distance
        along its heading; registration then moved it by `along`. So the true travel is about
        slip * wd + along, and true / wheel = slip + along / wd. Only scans where the terrain
        constrains the heading direction count; on flat ground the estimate is held."""
        if self.wdist_last is None:
            self.wdist_last = self.wdist
            return
        wd = self.wdist - self.wdist_last
        self.wdist_last = self.wdist
        if not observed:
            return
        self.slip_acc_c += along * (1.0 if wd >= 0 else -1.0)
        self.slip_acc_w += abs(wd)
        if self.slip_acc_w < self.p["slip_window"]:
            return
        target = self.slip + self.slip_acc_c / self.slip_acc_w
        target = max(self.p["slip_min"], min(self.p["slip_max"], target))
        self.slip += self.p["slip_eta"] * (target - self.slip)
        self.slip_acc_c, self.slip_acc_w = 0.0, 0.0

    def register_xy(self, w, heading=None):
        """Horizontal scan-to-map alignment (a LiDAR odometry correction for wheel slip).
        Shifting the scan by (dx, dy) changes the map height under each hit cell by about
        grad(mu) . (dx, dy), so a least-squares fit of the height residuals against the map
        gradient (plus a free height offset, which register_z handles) gives the shift. Only
        cells first seen at least register_xy_min_age s ago count: cells mapped from the last
        few scans carry the same drift as the current pose and would just agree with it.
        Directions the terrain does not constrain (flat ground, a long uniform slope) get no
        correction. Returns (dx, dy, cells)."""
        res, n, half = self.p["resolution"], self.n, self.half
        ix = np.floor((w[:, 0] + half) / res).astype(np.int64)
        iy = np.floor((w[:, 1] + half) / res).astype(np.int64)
        ok = (ix >= 1) & (ix < n - 1) & (iy >= 1) & (iy < n - 1)
        lin = iy[ok] * n + ix[ok]
        if lin.size == 0:
            return 0.0, 0.0, 0, False
        cnt = np.bincount(lin, minlength=n * n)
        hit = np.flatnonzero(cnt)
        var, gv = self.var, self.p["gate_var"]

        def good(c):
            return np.isfinite(var[c]) & (var[c] < gv) & (self.nobs[c] >= 3)

        g = (good(hit) & good(hit - 1) & good(hit + 1) & good(hit - n) & good(hit + n)
             & (self.t_now - self.tfirst[hit] >= self.p["register_xy_min_age"]))
        cells = hit[g]
        if cells.size < self.p["register_xy_min_cells"]:
            return 0.0, 0.0, int(cells.size), False
        zbar = np.bincount(lin, weights=w[ok, 2], minlength=n * n)[cells] / cnt[cells]
        d = zbar - self.mu[cells]
        gx = (self.mu[cells + 1] - self.mu[cells - 1]) / (2 * res)
        gy = (self.mu[cells + n] - self.mu[cells - n]) / (2 * res)
        d = d - np.median(d)
        keep = (np.abs(d) < 0.1) & (np.hypot(gx, gy) < 1.0)     # drop seams and steps
        if keep.sum() < self.p["register_xy_min_cells"]:
            return 0.0, 0.0, int(keep.sum()), False
        d, gx, gy = d[keep], gx[keep], gy[keep]
        d = d - d.mean()
        G = np.column_stack([gx - gx.mean(), gy - gy.mean()])
        H = G.T @ G / len(d)
        b = G.T @ d / len(d)
        ev, V = np.linalg.eigh(H)
        # solve only along well-observed directions (enough gradient variation)
        step = np.zeros(2)
        obs_h = False
        for k in range(2):
            if ev[k] > self.p["register_xy_min_grad"] ** 2:
                step += V[:, k] * (V[:, k] @ b) / ev[k]
                if heading is not None and abs(V[0, k] * heading[0] + V[1, k] * heading[1]) > 0.7:
                    obs_h = True
        # a scan displaced by delta has residuals d = z - mu(x + delta) ~ -grad . delta, so the
        # fit gives -delta: exactly the shift that moves the scan back
        lim = self.p["register_xy_max_step"]
        nrm = float(np.hypot(*step))
        if nrm > lim:
            step *= lim / nrm
        step *= self.p["register_xy_gain"]
        return float(step[0]), float(step[1]), int(len(d)), obs_h

    def fuse(self, w, rng):
        res, n, half = self.p["resolution"], self.n, self.half
        ix = np.floor((w[:, 0] + half) / res).astype(np.int64)
        iy = np.floor((w[:, 1] + half) / res).astype(np.int64)
        ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        lin = iy[ok] * n + ix[ok]
        if lin.size == 0:
            return
        sig = self.p["meas_sigma0"] + self.p["meas_sigma_k"] * rng[ok]
        cnt = np.bincount(lin, minlength=n * n)
        hit = np.flatnonzero(cnt)
        zbar = np.bincount(lin, weights=w[ok, 2], minlength=n * n)[hit] / cnt[hit]
        vm = np.bincount(lin, weights=sig ** 2, minlength=n * n)[hit] / cnt[hit]

        mu, var = self.mu[hit], self.var[hit]
        new = ~np.isfinite(var)
        d = zbar - mu
        conf = ~new & (var < self.p["gate_var"])
        # map calibration: re-observed cells, first seen a while ago (older map vs this scan)
        old = conf & (self.t_now - self.tfirst[hit] >= self.p["calib_min_age"])
        self.mcal.update(d[old], var[old], vm[old])
        out = conf & (d * d > 16.0 * (var + vm))
        outl = self.outl[hit].copy()
        outl[out] += 1
        reset = out & (outl >= 3)
        upd = ~new & ~out
        k = np.where(upd, var / np.where(upd, var + vm, 1.0), 0.0)
        mu = np.where(upd, mu + k * d, mu)
        var = np.where(upd, (1 - k) * var, var)
        first = new | reset
        self.tfirst[hit[new]] = self.t_now
        mu = np.where(first, zbar, mu)
        var = np.where(first, vm, var)
        outl[~out | reset] = 0
        self.mu[hit], self.var[hit], self.outl[hit] = mu, var, outl
        self.nobs[hit] += (~out | reset).astype(np.int32)
        known = np.isfinite(self.var)
        self.var[known] += self.p["process_q"]

    # --- outputs -------------------------------------------------------------------------------
    def broadcast(self, stamp, pose):
        """TF base_footprint -> emap (inverse of the WIO pose), so RViz can draw the map."""
        x, y, z, yaw, roll, pitch = pose
        R = rot(roll, pitch, yaw)
        Rinv = R.T
        tinv = -Rinv @ np.array([x, y, z])
        qx, qy, qz, qw = rot_to_quat(Rinv)
        msg = TransformStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = f"{self.robot}/base_footprint"
        msg.child_frame_id = f"{self.robot}/emap"
        t = msg.transform
        t.translation.x, t.translation.y, t.translation.z = (float(v) for v in tinv)
        t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w = (float(qx), float(qy),
                                                                  float(qz), float(qw))
        self.tf_pub.sendTransform(msg)

    def cells(self):
        known = np.flatnonzero(np.isfinite(self.var))
        res, n, half = self.p["resolution"], self.n, self.half
        cx = (known % n + 0.5) * res - half
        cy = (known // n + 0.5) * res - half
        return known, cx, cy

    def publish(self, stamp):
        known, cx, cy = self.cells()
        fields = [PointField(name=nm, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, nm in enumerate(("x", "y", "z", "sigma", "sigma_cal"))]
        v = self.var[known]
        pts = np.column_stack([cx, cy, self.mu[known], np.sqrt(v),
                               self.mcal.sigma(v)]).astype(np.float32)
        header = PointCloud2().header
        header.stamp = stamp
        header.frame_id = f"{self.robot}/emap"
        self.pub.publish(point_cloud2.create_cloud(header, fields, pts))

    def snapshot(self, t, pose):
        if self.diag:
            self.diag.flush()
            self.reg_log.flush()
        path = os.path.join(self.p["snapshot_dir"], f"t_{t:07.2f}.npz")
        np.savez_compressed(path, mu=self.mu.astype(np.float32),
                            var=self.var.astype(np.float32), nobs=self.nobs, n=self.n,
                            resolution=self.p["resolution"], half=self.half, t=t,
                            init_t=self.init_t, wio_pose=np.array(pose),
                            calib=self.mcal.c,
                            calib_r=self.mcal.r_ref if self.mcal.r_ref is not None else 0.0)


def main():
    rclpy.init()
    node = ElevationMapper()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise   # a real error; during shutdown rclpy can fail to take a last message
    finally:
        if node.diag:
            node.diag.close()
            node.reg_log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
