#!/usr/bin/env python3
"""The robot's view of moving obstacles: LiDAR detection + multi-object tracking.
Robot-side only: uses the (weather-degraded) point cloud and the robot's own pose estimate
(TF <robot>/emap from elevation_mapper.py), never ground truth.

0. Rain clutter removal: in the organized scan (rings x columns), a point is kept only if a
   horizontal neighbour has a similar range (`range_continuity`); raindrop echoes are
   isolated in the range image.
1. Detection, per scan, in the gravity-aligned map frame: points on a 0.4 m grid; a point is
   "high" if it stands more than `height_thr` above the lowest point of its cell, or if its
   whole cell floats more than 0.4 m above the lowest point of the 8 neighbouring cells
   (terrain within 0.4-0.8 m rises much less; pedestrians and vehicles are walls of points;
   a low vehicle far away may be hit by one ring only, in cells with no ground of their own). High points
   with fewer than 2 neighbours within one 0.15 m voxel are dropped (`despeckle`: raindrop
   echoes float alone, real surfaces are continuous). A cell with at least `min_high_pts`
   high points is an obstacle cell. Clusters must also be dense enough for their distance:
   at least k_density x the beam columns crossing one cell (a real object is hit by every
   column crossing it, raindrop echoes by a few per cent), so rain clutter near the sensor,
   where beams are dense, is rejected. Obstacle cells are grouped
   (8-connected) into clusters; each cluster's high points give a centroid.
2. Tracking: one constant-velocity Kalman filter per object (state x, y, vx, vy),
   greedy nearest-neighbour association within `gate` metres, tracks confirmed after
   `confirm_hits` hits and deleted after `max_miss_s` without one.

Out: /<robot>/tracks (visualization_msgs/MarkerArray: confirmed tracks and velocity arrows,
frame <robot>/emap), /<robot>/tracks_state (PointCloud2, one point per confirmed track with
fields x y vx vy sxx syy sxy, then rc0..rc5 and rq0..rq5: the 95 % prediction radii (m) at the
horizons in conformal.HORIZONS (0.1 ... 2.5 s) from the Kalman covariance (rc; + process noise if
cov_process) and from online conformal calibration of past prediction errors (rq), then rr0..rr5:
the relaxed conformal radii (online alpha conformal_alpha_relaxed = 0.175 + the same offline
offset, so >= 80 % by the union bound; used by planner B4 only while it is stuck), for planners)
and, if log_file is set, pred_<stamp>.csv (t,id,x,y,vx,vy,h,rc,rcq,rq,rr per track and horizon;
rc without, rcq with process noise) and a CSV per scan per confirmed track:
t,id,x,y,vx,vy,sxx,syy,sxy,n_pts,robot_x,robot_y,robot_yaw   (map frame, m, m/s, m^2)
plus one row per scan with id 0 (robot pose; n_pts = number of detections).
"""
import math
import os
import sys

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Point
from sensor_msgs.msg import PointCloud2, PointField

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from conformal import HORIZONS, AgentConformal, cov_radius  # noqa: E402
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def quat_to_rot(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def stamp_s(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


# --- detection --------------------------------------------------------------------------------
def range_continuous(xyz, rel=0.03, abs_tol=0.15):
    """xyz: organized (rows, cols, 3) scan. True where a point's range matches a horizontal
    neighbour's (same ring, next column, wrapping) within max(abs_tol, rel * range): real
    surfaces are continuous in the range image; a raindrop echo is not (the beams beside it
    pass through and hit something metres further away)."""
    r = np.linalg.norm(xyz, axis=2)
    tol = np.maximum(abs_tol, rel * r)
    with np.errstate(invalid="ignore"):      # inf - inf for beams with no return
        left = np.abs(r - np.roll(r, 1, axis=1)) < tol
        right = np.abs(r - np.roll(r, -1, axis=1)) < tol
    return np.isfinite(r) & (left | right)


def _enc(v):
    v = v + (1 << 20)
    return (v[:, 0] << 42) | (v[:, 1] << 21) | v[:, 2]


def supported(pts, sel, voxel=0.15, min_nb=2):
    """For points pts[sel]: True if at least min_nb other points lie in the 3x3x3 voxels
    around them. Raindrop echoes float alone; real surfaces are continuous."""
    vox = np.floor(pts / voxel).astype(np.int64)
    codes, counts = np.unique(_enc(vox), return_counts=True)
    q = vox[sel]
    total = np.zeros(len(q), dtype=np.int64)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                k = _enc(q + np.array([dx, dy, dz]))
                pos = np.searchsorted(codes, k)
                pos = np.minimum(pos, len(codes) - 1)
                total += np.where(codes[pos] == k, counts[pos], 0)
    return total - 1 >= min_nb


def detect(pts, cell=0.4, height_thr=0.25, min_high_pts=3, despeckle=True,
           origin=(0.0, 0.0), az_res=2 * math.pi / 1024, k_density=1.2, nb_height_thr=0.4):
    """pts: (N, 3) gravity-aligned. Returns list of (cx, cy, n_high_points, extent), extent =
    largest horizontal distance of the cluster's high points from its centroid (m).

    A cluster at distance d must have at least k_density * cell / (d * az_res) high points:
    a real object is hit by every beam column crossing it (~65/d columns per 0.4 m at
    1024 columns), raindrop echoes only by a few per cent of them."""
    if len(pts) == 0:
        return []
    ij = np.floor(pts[:, :2] / cell).astype(np.int64)
    keys, inv = np.unique(ij, axis=0, return_inverse=True)
    inv = inv.ravel()
    zmin = np.full(len(keys), np.inf)
    np.minimum.at(zmin, inv, pts[:, 2])
    # ground reference also from the 8 neighbouring cells: a low vehicle far away may be hit
    # by a single ring, in cells holding no ground point of their own
    kc = (keys[:, 0] + (1 << 30)) << 32 | (keys[:, 1] + (1 << 30))
    order = np.argsort(kc)
    kc_s, zmin_s = kc[order], zmin[order]
    nbmin = zmin.copy()
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            k = (keys[:, 0] + dx + (1 << 30)) << 32 | (keys[:, 1] + dy + (1 << 30))
            pos = np.minimum(np.searchsorted(kc_s, k), len(kc_s) - 1)
            nbmin = np.minimum(nbmin, np.where(kc_s[pos] == k, zmin_s[pos], np.inf))
    floats = zmin > nbmin + nb_height_thr          # whole cell stands above its neighbours
    high = (pts[:, 2] > zmin[inv] + height_thr) | floats[inv]
    if despeckle and high.any():
        idx = np.flatnonzero(high)
        high[idx[~supported(pts, idx)]] = False
    n_high = np.bincount(inv[high], minlength=len(keys))
    obst = np.flatnonzero(n_high >= min_high_pts)
    if obst.size == 0:
        return []
    # 8-connected components over obstacle cells
    cells = {tuple(keys[k]): k for k in obst}
    label, comps = {}, []
    for c in cells:
        if c in label:
            continue
        stack, comp = [c], []
        label[c] = len(comps)
        while stack:
            a = stack.pop()
            comp.append(cells[a])
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    b = (a[0] + dx, a[1] + dy)
                    if b in cells and b not in label:
                        label[b] = len(comps)
                        stack.append(b)
        comps.append(comp)
    out = []
    for comp in comps:
        m = high & np.isin(inv, comp)
        p = pts[m]
        cx, cy = float(p[:, 0].mean()), float(p[:, 1].mean())
        d = max(0.5, math.hypot(cx - origin[0], cy - origin[1]))
        if m.sum() >= max(min_high_pts, k_density * cell / (d * az_res)):
            ext = float(np.hypot(p[:, 0] - cx, p[:, 1] - cy).max())
            out.append((cx, cy, int(m.sum()), ext))
    return out


# --- tracking ---------------------------------------------------------------------------------
class Track:
    _next = 1

    def __init__(self, x, y, t, r):
        self.id = Track._next
        Track._next += 1
        self.x = np.array([x, y, 0.0, 0.0])
        self.P = np.diag([r, r, 1.0, 1.0])
        self.t = t
        self.t_hit = t
        self.hits = 1
        self.n_pts = 0
        self.ext = 0.0          # half-extent: running max of the cluster extent, slow decay
        self.rc = [0.0] * len(HORIZONS)
        self.rq = [0.0] * len(HORIZONS)
        self.rr = [0.0] * len(HORIZONS)

    def predict(self, t, q):
        dt = max(0.0, t - self.t)
        if dt == 0.0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.array([[0.5 * dt * dt, 0], [0, 0.5 * dt * dt], [dt, 0], [0, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + q * (G @ G.T)
        self.t = t

    def update(self, z, r):
        H = np.zeros((2, 4))
        H[0, 0] = H[1, 1] = 1.0
        S = H @ self.P @ H.T + r * np.eye(2)
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ (np.asarray(z) - H @ self.x)
        self.P = (np.eye(4) - K @ H) @ self.P


class ObjectTracker(Node):
    def __init__(self):
        super().__init__("object_tracker")
        P = {"robot": "ugv_01", "cell": 0.4, "height_thr": 0.25, "min_high_pts": 3,
             "max_range": 15.0, "body_x": 0.6, "body_y": 0.45, "gate": 1.5,
             "meas_sigma": 0.15, "accel_sigma": 1.0, "confirm_hits": 3, "max_miss_s": 1.0,
             "despeckle": True, "k_density": 1.2, "lidar_beams": 1024,
             "range_continuity": True, "log_file": "",
             "conformal_alpha": 0.025, "conformal_alpha_relaxed": 0.175, "conformal_eta": 0.5,
             "ext_decay": 0.98, "ext_max": 0.6, "cov_process": False,
             "est_err_q": -1.0, "calib_file": "~/.dupe_sim/tracker_calib.yaml"}
        for k, v in P.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in P}
        r = self.p["robot"]
        self.robot = r
        self.frame = f"{r}/emap"
        self.tracks = []
        self.queue = []
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(PointCloud2, f"/{r}/scan/points", self.on_cloud,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(MarkerArray, f"/{r}/tracks", 1)
        self.pub_state = self.create_publisher(PointCloud2, f"/{r}/tracks_state", 1)
        self.create_timer(0.05, self.process)
        self.log = None
        if self.p["log_file"]:
            self.log = open(self.p["log_file"], "w")
            self.log.write("t,id,x,y,vx,vy,sxx,syy,sxy,n_pts,robot_x,robot_y,robot_yaw,ext\n")
        self.conformal = AgentConformal(self.p["conformal_alpha"], self.p["conformal_eta"])
        self.conformal_rr = AgentConformal(self.p["conformal_alpha_relaxed"],
                                           self.p["conformal_eta"])
        # offline part of the radius: 97.5 % quantile of the tracker's own position error vs
        # ground truth (calib_tracker.py); the online part covers prediction vs later estimate
        self.est_q = float(self.p["est_err_q"])
        src = "parameter"
        if self.est_q < 0:
            self.est_q, src = 0.0, "none (run calib_tracker.py)"
            path = os.path.expanduser(self.p["calib_file"])
            if os.path.exists(path):
                import yaml
                with open(path) as f:
                    self.est_q = float((yaml.safe_load(f) or {}).get("est_err_q", 0.0))
                src = path
        self.radii = {}
        self.pred_log = None
        if self.p["log_file"]:
            d, b = os.path.split(self.p["log_file"])
            self.pred_log = open(os.path.join(d, b.replace("tracks_", "pred_", 1)), "w")
            self.pred_log.write("t,id,x,y,vx,vy,h,rc,rcq,rq,rr\n")
        self.get_logger().info(f"conformal radii: online alpha {self.p['conformal_alpha']} + "
                               f"offline offset {self.est_q:.2f} m ({src})")
        self.get_logger().info(f"tracking obstacles in {self.frame}; log -> "
                               f"{self.p['log_file'] or 'off'}")

    def on_cloud(self, msg):
        self.queue.append(msg)
        if len(self.queue) > 10:
            self.queue.pop(0)

    def process(self):
        """Handle queued scans once the map-frame pose for their time stamp exists."""
        while self.queue:
            msg = self.queue[0]
            stamp = Time.from_msg(msg.header.stamp)
            try:
                tf_pts = self.tf.lookup_transform(self.frame, msg.header.frame_id, stamp)
                tf_rob = self.tf.lookup_transform(self.frame, f"{self.robot}/base_footprint",
                                                  stamp)
                tf_body = self.tf.lookup_transform(f"{self.robot}/base_footprint",
                                                   msg.header.frame_id, Time())
            except Exception:
                newest = self.queue[-1]
                if stamp_s(newest) - stamp_s(msg) > 0.5:
                    self.queue.pop(0)      # its pose never arrived: drop
                    continue
                return
            self.queue.pop(0)
            self.process_scan(msg, tf_pts, tf_rob, tf_body)

    def process_scan(self, msg, tf_pts, tf_rob, tf_body):
        t = stamp_s(msg)
        pts = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z")).astype(np.float64)
        if msg.height > 1 and self.p["range_continuity"]:
            org = pts.reshape(msg.height, msg.width, 3)
            pts = org[range_continuous(org)]
        else:
            pts = pts[np.all(np.isfinite(pts), axis=1)]
        rng = np.linalg.norm(pts, axis=1)
        pts = pts[(rng > 0.3) & (rng < self.p["max_range"])]
        # drop hits on the robot itself (box around base_footprint)
        b = tf_body.transform
        Rb = quat_to_rot(b.rotation.x, b.rotation.y, b.rotation.z, b.rotation.w)
        base = (Rb @ pts.T).T + np.array([b.translation.x, b.translation.y, b.translation.z])
        own = ((np.abs(base[:, 0]) < self.p["body_x"]) & (np.abs(base[:, 1]) < self.p["body_y"])
               & (base[:, 2] < 0.6))
        pts = pts[~own]
        m = tf_pts.transform
        R = quat_to_rot(m.rotation.x, m.rotation.y, m.rotation.z, m.rotation.w)
        w = (R @ pts.T).T + np.array([m.translation.x, m.translation.y, m.translation.z])
        dets = detect(w, self.p["cell"], self.p["height_thr"], self.p["min_high_pts"],
                      self.p["despeckle"], (m.translation.x, m.translation.y),
                      2 * math.pi / self.p["lidar_beams"], self.p["k_density"])

        q = self.p["accel_sigma"] ** 2
        r = self.p["meas_sigma"] ** 2
        for tr in self.tracks:
            tr.predict(t, q)
        # greedy nearest-neighbour association
        pairs = sorted(((math.hypot(tr.x[0] - d[0], tr.x[1] - d[1]), i, j)
                        for i, tr in enumerate(self.tracks) for j, d in enumerate(dets)))
        used_t, used_d = set(), set()
        for dist, i, j in pairs:
            if dist > self.p["gate"]:
                break
            if i in used_t or j in used_d:
                continue
            tr = self.tracks[i]
            tr.update(dets[j][:2], r)
            tr.t_hit, tr.hits, tr.n_pts = t, tr.hits + 1, dets[j][2]
            tr.ext = self.grow_ext(tr.ext, dets[j][3], t - tr.t_ext if hasattr(tr, "t_ext") else 0)
            tr.t_ext = t
            used_t.add(i)
            used_d.add(j)
        for j, d in enumerate(dets):
            if j not in used_d:
                tr = Track(d[0], d[1], t, r)
                tr.n_pts = d[2]
                tr.ext, tr.t_ext = min(d[3], self.p["ext_max"]), t
                self.tracks.append(tr)
        self.tracks = [tr for tr in self.tracks
                       if t - tr.t_hit <= (self.p["max_miss_s"] if tr.hits >= self.p["confirm_hits"]
                                           else 0.3)]
        conf = [tr for tr in self.tracks if tr.hits >= self.p["confirm_hits"]]

        # prediction radii per horizon: Kalman covariance (B2) and online conformal (B3)
        rq = self.conformal.step(t, [(tr.id, *tr.x) for tr in conf])
        rr = self.conformal_rr.step(t, [(tr.id, *tr.x) for tr in conf])
        qa = self.p["accel_sigma"] ** 2
        for tr in conf:
            rc = [cov_radius(tr.P, h) for h in HORIZONS]
            rcq = [cov_radius(tr.P, h, qa) for h in HORIZONS]
            tr.rc = rcq if self.p["cov_process"] else rc
            tr.rq = [q + self.est_q for q in rq[tr.id]]
            tr.rr = [min(q + self.est_q, s) for q, s in zip(rr[tr.id], tr.rq)]
            if self.pred_log:
                for h, a, b_, c, d_ in zip(HORIZONS, rc, rcq, tr.rq, tr.rr):
                    self.pred_log.write(f"{t:.3f},{tr.id},{tr.x[0]:.3f},{tr.x[1]:.3f},"
                                        f"{tr.x[2]:.3f},{tr.x[3]:.3f},{h},{a:.3f},{b_:.3f},"
                                        f"{c:.3f},{d_:.3f}\n")

        rt = tf_rob.transform
        rq = rt.rotation
        ryaw = math.atan2(2 * (rq.w * rq.z + rq.x * rq.y), 1 - 2 * (rq.y * rq.y + rq.z * rq.z))
        if self.log:
            self.n_rows = getattr(self, "n_rows", 0) + 1
            if self.n_rows % 20 == 0:
                self.log.flush()
                if self.pred_log:
                    self.pred_log.flush()
            # id 0 = one row per scan (robot pose, number of detections in n_pts)
            self.log.write(f"{t:.3f},0,nan,nan,nan,nan,nan,nan,nan,{len(dets)},"
                           f"{rt.translation.x:.3f},{rt.translation.y:.3f},{ryaw:.4f},nan\n")
            for tr in conf:
                x, y, vx, vy = tr.x
                self.log.write(f"{t:.3f},{tr.id},{x:.3f},{y:.3f},{vx:.3f},{vy:.3f},"
                               f"{tr.P[0, 0]:.5f},{tr.P[1, 1]:.5f},{tr.P[0, 1]:.5f},{tr.n_pts},"
                               f"{rt.translation.x:.3f},{rt.translation.y:.3f},{ryaw:.4f},"
                               f"{tr.ext:.3f}\n")
        self.publish(msg.header.stamp, conf)

    def grow_ext(self, ext, new, dt):
        """Running maximum (a LiDAR sees one or two faces of an agent, so a single scan
        under-reads it), decaying by ext_decay per second, capped at ext_max (merged clusters)."""
        return min(self.p["ext_max"], max(ext * self.p["ext_decay"] ** max(0.0, dt), new))

    def publish(self, stamp, tracks):
        # machine-readable: one point per confirmed track (map frame)
        nh = len(HORIZONS)
        names = (("x", "y", "vx", "vy", "sxx", "syy", "sxy")
                 + tuple(f"rc{k}" for k in range(nh)) + tuple(f"rq{k}" for k in range(nh))
                 + tuple(f"rr{k}" for k in range(nh)) + ("ext",))
        fields = [PointField(name=nm, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, nm in enumerate(names)]
        data = np.array([[tr.x[0], tr.x[1], tr.x[2], tr.x[3], tr.P[0, 0], tr.P[1, 1], tr.P[0, 1],
                          *tr.rc, *tr.rq, *tr.rr, tr.ext] for tr in tracks],
                        dtype=np.float32).reshape(-1, len(names))
        header = PointCloud2().header
        header.stamp = stamp
        header.frame_id = self.frame
        self.pub_state.publish(point_cloud2.create_cloud(header, fields, data))

        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for tr in tracks:
            for kind in ("pos", "vel", "zone"):
                mk = Marker()
                mk.header.frame_id = self.frame
                mk.header.stamp = stamp
                mk.ns = kind
                mk.id = tr.id
                mk.lifetime = Duration(seconds=0.5).to_msg()
                mk.pose.orientation.w = 1.0
                mk.color.r, mk.color.g, mk.color.b, mk.color.a = (1.0, 0.3, 0.1, 0.9)
                if kind == "zone":
                    # predicted position in 1 s with its calibrated 95 % radius (as in the
                    # platform's replay): orange translucent disc
                    k1 = HORIZONS.index(1.0) if 1.0 in HORIZONS else 0
                    mk.type = Marker.CYLINDER
                    mk.pose.position.x = float(tr.x[0] + tr.x[2] * HORIZONS[k1])
                    mk.pose.position.y = float(tr.x[1] + tr.x[3] * HORIZONS[k1])
                    mk.scale.x = mk.scale.y = max(0.3, 2 * float(tr.rq[k1]))
                    mk.scale.z = 0.02
                    mk.color.r, mk.color.g, mk.color.b, mk.color.a = (0.96, 0.45, 0.19, 0.22)
                elif kind == "pos":
                    mk.color.r, mk.color.g, mk.color.b, mk.color.a = (0.15, 0.49, 0.88, 0.95)
                    mk.type = Marker.CYLINDER
                    mk.pose.position.x, mk.pose.position.y = float(tr.x[0]), float(tr.x[1])
                    s = 2 * math.sqrt(max(tr.P[0, 0], tr.P[1, 1]))  # 1-sigma diameter
                    mk.scale.x = mk.scale.y = max(0.3, s)
                    mk.scale.z = 0.05
                else:
                    mk.type = Marker.ARROW
                    mk.scale.x, mk.scale.y, mk.scale.z = 0.08, 0.15, 0.15
                    a, b = Point(), Point()
                    a.x, a.y = float(tr.x[0]), float(tr.x[1])
                    b.x, b.y = float(tr.x[0] + tr.x[2]), float(tr.x[1] + tr.x[3])
                    mk.points = [a, b]
                arr.markers.append(mk)
        self.pub.publish(arr)


def main():
    rclpy.init()
    node = ObjectTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        if node.log:
            node.log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
