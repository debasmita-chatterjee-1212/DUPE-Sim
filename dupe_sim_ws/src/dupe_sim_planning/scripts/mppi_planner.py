#!/usr/bin/env python3
"""Baseline planner B1: terrain- and obstacle-aware MPPI on the robot's own perception.

Inputs (robot side only, no ground truth):
  /<robot>/elevation_map   (PointCloud2 x y z sigma, frame <robot>/emap, ~1 Hz)
  /<robot>/tracks_state    (PointCloud2 x y vx vy sxx syy sxy, frame <robot>/emap)
  TF <robot>/emap <- <robot>/base_footprint (the robot's own pose estimate)
  goals from the scenario file (`goals: [[x, y], ...]`, metres in the map frame = the robot's
  start pose; the robot spawns at the world origin facing +x, so these are world x, y)
Out: /<robot>/cmd_vel, /<robot>/nav_status ("running" / "done"), /<robot>/mppi_path (nav
  Path of the nominal rollout, for RViz), and a CSV log for nav_eval.py.

Traversability (from the elevation map, 0.2 m cells): slope from central differences, step =
largest height jump to a neighbour. Lethal if slope > max_slope_deg (18: the robot's nose hits
sharper slope changes) or step > max_step; lethal cells are inflated by the robot radius.
Cost = slope / max_slope in [0, 1]; unknown cells cost `unknown_cost`.

MPPI (Williams et al. 2017): K control sequences (v, w) of T steps around the nominal one,
unicycle rollouts, cost per sample = sum over steps of
  w_terrain * terrain cost  (+ lethal penalty)
  w_goal_run * distance to goal  +  w_goal * distance at the end
  w_obs * max(0, r_safe - d)^2 for each track, predicted at constant velocity (+ collision
      penalty when d < r_coll)
  w_turn * w^2
then the information-theoretic weighted average with temperature `lam` (relative to the
cost spread). Variants (benchmark names; same core, only the margins differ):
  B1 margin=none,      map_unc=none : NOMINAL. Map heights and track means only.
  B2 margin=cov,       map_unc=raw  : each track's predicted position is widened by the 95 %
                                      radius of the tracker's Kalman covariance (rc*), and map cells
                                      cost w_unc * min(1, 2 sigma / unc_ref) with the map's own sigma.
  B3 margin=conformal, map_unc=cal  : the radius is the per-track online conformal quantile of
                                      past constant-velocity prediction errors (rq*), and the map
                                      sigma is the conformally calibrated one (sigma_cal).
The margin is added to r_safe and r_coll at every step of the horizon (interpolated between the
published horizons).
  B3L as B3 with margin_soft 0.5, margin_hard_t 1.0: the hard margin only for the first second.
  B4 = B3L + two anti-freezing rules (week 14; b3 showed the margin planners freeze in crowds):
     relax=stuck  : a progress monitor. If the distance to the goal shrank by less than
                    relax_progress m over the last relax_window s, the relaxation level rho rises
                    (relax_rate /s, to 1); with progress it falls back (relax_decay /s). The margin
                    is (1 - rho) rq + rho rr, where rr is the tracker's relaxed conformal radius
                    (>= 80 % coverage instead of >= 95 %), and the hard-margin horizon shrinks from
                    margin_hard_t to relax_hard_t. So the planner gives up calibrated coverage
                    only while it is stuck, and only down to a stated level.
     gate=closing : only agents that are closing in on the robot (relative velocity pointing at
                    it) get the horizon-growing margin; an agent moving away keeps the margin of
                    the first horizon (its current-position uncertainty). A heuristic relevance
                    filter: it is not part of the coverage guarantee.
  size_aware (any planner, week 14): the collision radius of each track is
     max(r_coll, r_robot + ext + coll_pad), where ext is the tracker's estimate of the agent's
     half-extent (largest distance of its LiDAR points from the centroid, running maximum) and
     r_robot the robot's half-diagonal (0.41 m); r_safe grows by the same amount. One circle
     size for everyone (r_coll 0.75) is enough for pedestrians (0.41 + 0.25) but not for the
     corners of a 1.0 x 0.6 m vehicle (0.41 + 0.58): b4's one B4 contact in enc_react.
  Path missions (platform M2; scenario mission: {kind: path, points: [...]}): instead of
     driving to each goal, the robot follows the polyline start -> points. A PathTracker
     keeps the progress s along it (projection, monotonic, searched near the last s so
     loops and crossings do not jump); the MPPI goal is the point path_lookahead m ahead,
     and every rollout pays w_path * (distance to the path ahead)^2. A vertex counts as
     passed when s passes it; the mission is done at the end of the path. A corridor:
     distance beyond path_corridor (1.5 m) costs w_corridor * excess^2 on top, so when
     people block the path the robot steps round them within the corridor or waits,
     instead of a long detour (mission 'hills' run 18: a 6 m swerve alongside two
     pedestrians crossing southwards).
  goal_corridor (goal missions; 0 = off, the default and b1-b5 behaviour): the same corridor
     cost around the straight leg from where the robot was when it reached the previous goal
     (the start for the first) to the current goal, goal_corridor m wide on each side, with
     no pull towards the leg inside it. In dense crowds it stops detours from growing into
     loops (platform crowd mission: 6.4 m off the leg, 66 % of steps relaxed).
"""
import math
import os

import numpy as np

# --- planning core (no ROS: also used by the offline tests) -----------------------------------

DEFAULTS = dict(
    res=0.2, max_slope_deg=18.0, max_step=0.25, robot_radius=0.4, unknown_cost=0.3,
    K=400, T=25, dt=0.1, v_max=0.6, w_max=1.0, sigma_v=0.2, sigma_w=0.6, lam=0.1,
    w_terrain=4.0, w_goal_run=1.0, w_goal=8.0, w_obs=60.0, w_turn=0.05,
    r_safe=1.5, r_coll=0.75, goal_tol=0.5, lethal=1.0e4, seed=0,
    margin="none", map_unc="none", w_unc=2.0, unc_ref=0.3, name="B1",
    margin_soft=1.0, margin_hard_t=99.0, w_coll=2000.0,
    relax="none", relax_window=3.0, relax_progress=0.3, relax_rate=0.5, relax_decay=0.2,
    relax_hard_t=0.5, gate="none",
    size_aware=False, r_robot=0.41, coll_pad=0.1,
    w_path=10.0, path_lookahead=1.5, path_corridor=1.5, w_corridor=300.0,
    goal_corridor=0.0)

# horizons (s) at which the tracker publishes prediction radii (rc* / rq* fields)
HORIZONS = (0.1, 0.5, 1.0, 1.5, 2.0, 2.5)


class TravGrid:
    """Terrain cost grid from elevation-map cells (x, y, z) in the map frame."""

    def __init__(self, p):
        self.p = p
        self.res = p["res"]
        self.cost = None
        self.x0 = self.y0 = 0.0

    def update(self, x, y, z, sigma=None):
        if len(x) == 0:
            return
        res = self.res
        self.x0, self.y0 = float(np.min(x)) - res, float(np.min(y)) - res
        nx = int((np.max(x) - self.x0) / res) + 3
        ny = int((np.max(y) - self.y0) / res) + 3
        mu = np.full((ny, nx), np.nan)
        mu[np.round((y - self.y0) / res).astype(int), np.round((x - self.x0) / res).astype(int)] = z
        known = np.isfinite(mu)
        pad = np.pad(mu, 1, constant_values=np.nan)
        gx = (pad[1:-1, 2:] - pad[1:-1, :-2]) / (2 * res)
        gy = (pad[2:, 1:-1] - pad[:-2, 1:-1]) / (2 * res)
        slope = np.degrees(np.arctan(np.hypot(gx, gy)))
        step = np.zeros_like(mu)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dx or dy:
                    nb = pad[1 + dy:1 + dy + mu.shape[0], 1 + dx:1 + dx + mu.shape[1]]
                    with np.errstate(invalid="ignore"):
                        step = np.fmax(step, np.abs(mu - nb))
        p = self.p
        with np.errstate(invalid="ignore"):
            cost = np.clip(slope / p["max_slope_deg"], 0.0, 1.0)
            lethal = known & ((slope > p["max_slope_deg"]) | (step > p["max_step"]))
        cost = np.where(np.isfinite(cost), cost, p["unknown_cost"])
        if sigma is not None:
            sg = np.full_like(mu, np.nan)
            sg[np.round((y - self.y0) / res).astype(int),
               np.round((x - self.x0) / res).astype(int)] = sigma
            unc = np.clip(2.0 * np.nan_to_num(sg) / p["unc_ref"], 0.0, 1.0)
            cost = cost + p["w_unc"] / p["w_terrain"] * unc   # same weight scale as terrain
        cost[~known] = p["unknown_cost"]
        # inflate lethal cells by the robot radius
        k = int(math.ceil(p["robot_radius"] / res))
        infl = lethal.copy()
        for dy in range(-k, k + 1):
            for dx in range(-k, k + 1):
                if dx * dx + dy * dy <= k * k:
                    infl |= np.roll(np.roll(lethal, dy, 0), dx, 1)
        cost[infl] = np.inf
        self.cost = cost

    def lookup(self, x, y):
        if self.cost is None:
            return np.full(np.shape(x), self.p["unknown_cost"])
        j = np.round((x - self.x0) / self.res).astype(int)
        i = np.round((y - self.y0) / self.res).astype(int)
        inside = (i >= 0) & (i < self.cost.shape[0]) & (j >= 0) & (j < self.cost.shape[1])
        out = np.full(np.shape(x), self.p["unknown_cost"])
        out[inside] = self.cost[i[inside], j[inside]]
        return out


class PathTracker:
    """Progress along a polyline (start + mission points) for path missions."""

    def __init__(self, points, start=(0.0, 0.0)):
        self.P = np.array([start] + [list(p) for p in points], dtype=float)
        seg = np.diff(self.P, axis=0)
        self.seglen = np.hypot(seg[:, 0], seg[:, 1])
        self.cum = np.concatenate([[0.0], np.cumsum(self.seglen)])
        self.L = float(self.cum[-1])
        self.s = 0.0
        self.xte = 0.0

    def point(self, s):
        s = min(max(s, 0.0), self.L)
        i = int(min(np.searchsorted(self.cum, s, side="right") - 1, len(self.seglen) - 1))
        f = 0.0 if self.seglen[i] < 1e-9 else (s - self.cum[i]) / self.seglen[i]
        return self.P[i] + f * (self.P[i + 1] - self.P[i])

    def project(self, x, y, s_lo, s_hi):
        """Nearest point of the path with arc length in [s_lo, s_hi]: (s, distance)."""
        best = (s_lo, np.inf)
        for i in range(len(self.seglen)):
            a0, a1 = self.cum[i], self.cum[i + 1]
            if a1 < s_lo or a0 > s_hi or self.seglen[i] < 1e-9:
                continue
            a, b = self.P[i], self.P[i + 1]
            ab = b - a
            f = np.clip(((x - a[0]) * ab[0] + (y - a[1]) * ab[1]) / self.seglen[i] ** 2, 0, 1)
            sp = np.clip(a0 + f * self.seglen[i], s_lo, s_hi)
            q = self.point(sp)
            d = math.hypot(x - q[0], y - q[1])
            if d < best[1]:
                best = (float(sp), d)
        return best

    def update(self, x, y):
        sp, d = self.project(x, y, max(0.0, self.s - 0.5), self.s + 3.0)
        self.s = max(self.s, sp)
        self.xte = d
        return self.s

    def passed(self, tol=0.5):
        """Number of mission points (vertices after the start) passed."""
        return int(np.sum(self.cum[1:] <= self.s + tol))

    def carrot(self, lookahead):
        return tuple(self.point(self.s + lookahead))

    def ahead(self, length, step=0.25):
        """Points of the path from s to s + length (for the rollout cost)."""
        ss = np.arange(self.s, min(self.L, self.s + length) + 1e-9, step)
        return np.array([self.point(v) for v in ss]) if len(ss) else self.P[-1:].copy()


class ProgressMonitor:
    """Relaxation level rho in [0, 1] from progress towards the current goal (B4)."""

    def __init__(self, p):
        self.p = p
        self.hist = []          # (t, distance to goal)
        self.goal = None
        self.rho = 0.0
        self.t_last = None

    def update(self, t, goal_index, dgoal):
        p = self.p
        dt = 0.0 if self.t_last is None else max(0.0, min(0.5, t - self.t_last))
        self.t_last = t
        if goal_index != self.goal:          # new goal: forget the history, keep rho
            self.goal, self.hist = goal_index, []
        self.hist.append((t, dgoal))
        while len(self.hist) > 1 and self.hist[1][0] <= t - p["relax_window"]:
            self.hist.pop(0)
        full = self.hist[0][0] <= t - p["relax_window"] + 0.15
        stuck = full and (self.hist[0][1] - dgoal) < p["relax_progress"]
        if stuck:
            self.rho = min(1.0, self.rho + p["relax_rate"] * dt)
        else:
            self.rho = max(0.0, self.rho - p["relax_decay"] * dt)
        return self.rho


def blend_margins(rq, rr, rho):
    """Margin between the strict (rq) and relaxed (rr) conformal radii; rr may be None."""
    if rq is None:
        return None
    if rr is None or rho <= 0.0 or len(rr) != len(rq):
        return rq
    return (1.0 - rho) * rq + rho * np.minimum(rr, rq)


def gate_closing(state, vel, tracks, margins):
    """Agents moving away from the robot keep only their first-horizon margin."""
    if margins is None or len(tracks) == 0 or len(margins) != len(tracks):
        return margins
    rel = tracks[:, :2] - np.asarray(state[:2])[None]
    relv = tracks[:, 2:4] - np.asarray(vel)[None]
    closing = (rel * relv).sum(1) < 0.0
    out = margins.copy()
    out[~closing] = margins[~closing, :1]
    return out


class MPPI:
    def __init__(self, p):
        self.p = p
        self.rng = np.random.default_rng(p["seed"])
        self.u = np.zeros((p["T"], 2))

    def solve(self, state, goal, grid, tracks, margins=None, hard_t=None, ext=None,
              path_pts=None, w_path=None, corridor=None):
        """state (x, y, yaw); goal (x, y); tracks: array (N, 4) x y vx vy (map frame);
        margins: None or array (N, len(HORIZONS)) of extra radius per published horizon.
        Returns (v, w), nominal rollout (T+1, 3), min predicted clearance to any track
        (centre distance minus the margin)."""
        p = self.p
        K, T, dt = p["K"], p["T"], p["dt"]
        eps = self.rng.normal(size=(K, T, 2)) * np.array([p["sigma_v"], p["sigma_w"]])
        U = self.u[None] + eps
        U[0] = self.u                                   # keep the nominal sequence itself
        U[..., 0] = np.clip(U[..., 0], 0.0, p["v_max"])
        U[..., 1] = np.clip(U[..., 1], -p["w_max"], p["w_max"])
        X = self.rollout(state, U)                      # (K, T, 3) states after each step

        cost = np.zeros(K)
        terr = grid.lookup(X[..., 0], X[..., 1])
        cost += np.where(np.isfinite(terr), p["w_terrain"] * terr, p["lethal"]).sum(1) * dt
        dg = np.hypot(X[..., 0] - goal[0], X[..., 1] - goal[1])
        cost += p["w_goal_run"] * dg.sum(1) * dt + p["w_goal"] * dg[:, -1]
        cost += p["w_turn"] * (U[..., 1] ** 2).sum(1) * dt
        if path_pts is not None and len(path_pts):
            wp = p["w_path"] if w_path is None else w_path
            cw = p["path_corridor"] if corridor is None else corridor
            dp = np.hypot(X[..., 0, None] - path_pts[None, None, :, 0],
                          X[..., 1, None] - path_pts[None, None, :, 1]).min(-1)
            if wp:
                cost += wp * (dp ** 2).sum(1) * dt
            cost += p["w_corridor"] * (np.maximum(0.0, dp - cw) ** 2).sum(1) * dt
        dmin = np.inf
        if len(tracks):
            tk = (np.arange(1, T + 1) * dt)[None, :, None]              # (1, T, 1)
            px = tracks[None, None, :, 0] + tracks[None, None, :, 2] * tk  # (1, T, N)
            py = tracks[None, None, :, 1] + tracks[None, None, :, 3] * tk
            d = np.hypot(X[..., 0][..., None] - px, X[..., 1][..., None] - py)  # (K, T, N)
            d_soft = d_hard = d
            if margins is not None and len(margins) == len(tracks):
                ts = np.arange(1, T + 1) * dt
                mg = np.stack([np.interp(ts, HORIZONS, m) for m in margins], axis=1)  # (T, N)
                # soft repulsion from a fraction of the margin; hard constraint with the full
                # margin, but only for the near future (beyond it the robot can still react)
                d_soft = d - p["margin_soft"] * mg[None]
                ht = p["margin_hard_t"] if hard_t is None else hard_t
                hard = (ts <= ht)[:, None]
                d_hard = d - np.where(hard, mg, 0.0)[None]
            r_coll = p["r_coll"]
            if p["size_aware"] and ext is not None and len(ext) == len(tracks):
                r_coll = np.maximum(p["r_coll"], p["r_robot"] + np.asarray(ext) + p["coll_pad"])
            r_safe = p["r_safe"] + (r_coll - p["r_coll"])
            cost += p["w_obs"] * (np.maximum(0.0, r_safe - d_soft) ** 2).sum((1, 2)) * dt
            cost += p["lethal"] * (d_hard < r_coll).any((1, 2))
            if p["w_coll"] > 0:
                # graded violation: when every sample violates the (widened) collision radius,
                # the flat lethal penalty ties them all and the goal term decides; this keeps
                # an ordering (shallower, later violations are better)
                urg = (1.0 - np.arange(T) / T)[None, :, None]
                cost += p["w_coll"] * (np.maximum(0.0, r_coll - d_hard) * urg).sum((1, 2)) * dt
            d = d_hard
            dmin = float(d[0].min())

        beta = cost.min()
        spread = max(1e-6, np.percentile(cost, 50) - beta)
        w = np.exp(-(cost - beta) / (p["lam"] * spread))
        w /= w.sum()
        self.u = np.einsum("k,ktc->tc", w, U)
        u0 = self.u[0].copy()
        nominal = self.rollout(state, self.u[None])[0]
        self.u = np.vstack([self.u[1:], self.u[-1:]])   # warm start for the next call
        return u0, np.vstack([np.asarray(state)[None], nominal]), dmin

    def rollout(self, state, U):
        dt = self.p["dt"]
        v, w = U[..., 0], U[..., 1]
        yaw = state[2] + np.cumsum(w * dt, axis=-1)
        yaw_mid = yaw - 0.5 * w * dt
        x = state[0] + np.cumsum(v * np.cos(yaw_mid) * dt, axis=-1)
        y = state[1] + np.cumsum(v * np.sin(yaw_mid) * dt, axis=-1)
        return np.stack([x, y, yaw], axis=-1)


# --- ROS node -----------------------------------------------------------------------------------

def main():
    import time as _t

    import rclpy
    import yaml
    from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped, Twist
    from nav_msgs.msg import Path
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    class MppiPlanner(Node):
        def __init__(self):
            super().__init__("mppi_planner")
            self.declare_parameter("robot", "ugv_01")
            self.declare_parameter("scenario", "")
            self.declare_parameter("log_file", "")
            for k, v in DEFAULTS.items():
                self.declare_parameter(k, v)
            r = self.get_parameter("robot").value
            p = {k: self.get_parameter(k).value for k in DEFAULTS}
            with open(self.get_parameter("scenario").value) as f:
                sc = yaml.safe_load(f) or {}
            p.update(sc.get("planner") or {})
            self.p = p
            self.goals = [tuple(map(float, g)) for g in sc.get("goals", [])]
            self.gi = 0
            self.leg_start = (0.0, 0.0)
            mi = sc.get("mission") or {}
            self.track = (PathTracker(mi.get("points") or self.goals)
                          if mi.get("kind") == "path" else None)
            self.robot, self.frame = r, f"{r}/emap"
            self.grid = TravGrid(p)
            self.mppi = MPPI(p)
            self.tracks = np.zeros((0, 4))
            self.margins = None
            self.ext = None                      # tracked half-extents (size_aware)
            self.relaxed = None                  # rr* (B4)
            self.monitor = ProgressMonitor(p)
            self.last_v = 0.0
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
            self.create_subscription(PointCloud2, f"/{r}/elevation_map", self.on_map, 1)
            self.create_subscription(PointCloud2, f"/{r}/tracks_state", self.on_tracks, 1)
            self.cmd = self.create_publisher(Twist, f"/{r}/cmd_vel", 10)
            self.status = self.create_publisher(String, f"/{r}/nav_status", 10)
            self.path_pub = self.create_publisher(Path, f"/{r}/mppi_path", 1)
            # the robot's 0.6 x 0.55 m footprint, for the belief panel (RViz)
            self.fp_pub = self.create_publisher(PolygonStamped, f"/{r}/footprint", 1)
            # for the belief panel: the mission route (start -> goals / path points) and the
            # robot's travelled path (its own estimate), both in the map frame
            self.route_pub = self.create_publisher(Path, f"/{r}/mission_route", 1)
            self.trail_pub = self.create_publisher(Path, f"/{r}/trail", 1)
            self.trail = []
            self.t_viz = -1.0
            self.create_timer(p["dt"], self.tick)
            self.done = False
            self.log = None
            if self.get_parameter("log_file").value:
                self.log = open(self.get_parameter("log_file").value, "w")
                self.log.write("t,goal,gx,gy,x,y,yaw,v,w,n_tracks,dmin_pred,solve_ms,rho\n")
                # the plan: 10 points of the nominal rollout per step (replay, platform M4)
                lf = self.get_parameter("log_file").value
                self.plan_log = open(os.path.join(os.path.dirname(lf), "plan_" +
                                                  os.path.basename(lf).split("_", 1)[-1]), "w")
                self.plan_log.write("t," + ",".join(f"x{i},y{i}" for i in range(10)) + "\n")
            self.get_logger().info(f"MPPI {p['name']} (margin={p['margin']}, map_unc="
                                   f"{p['map_unc']}, relax={p['relax']}, gate={p['gate']}, "
                                   f"size_aware={p['size_aware']}) to "
                                   f"{len(self.goals)} goals: {self.goals}")

        def on_map(self, msg):
            names = [f.name for f in msg.fields]
            sfield = {"raw": "sigma", "cal": "sigma_cal"}.get(self.p["map_unc"])
            if sfield and sfield not in names:
                sfield = "sigma"                     # older mapper: no calibrated sigma
            fn = ("x", "y", "z") + ((sfield,) if sfield else ())
            a = point_cloud2.read_points_numpy(msg, field_names=fn)
            if len(a):
                self.grid.update(a[:, 0].astype(float), a[:, 1].astype(float),
                                 a[:, 2].astype(float),
                                 a[:, 3].astype(float) if sfield else None)

        def on_tracks(self, msg):
            a = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "vx", "vy"))
            self.tracks = np.asarray(a, dtype=float).reshape(-1, 4)
            self.ext = None
            if self.p["size_aware"]:
                if "ext" in [f_.name for f_ in msg.fields]:
                    e = point_cloud2.read_points_numpy(msg, field_names=("ext",))
                    self.ext = np.asarray(e, dtype=float).reshape(-1)
                elif not getattr(self, "warned_ext", False):
                    self.get_logger().warn("tracks_state has no ext field (old tracker?): "
                                           "size_aware off")
                    self.warned_ext = True
            pre = {"cov": "rc", "conformal": "rq"}.get(self.p["margin"])
            self.margins = None
            if pre:
                fn = tuple(f"{pre}{k}" for k in range(len(HORIZONS)))
                if all(f in [f_.name for f_ in msg.fields] for f in fn):
                    m = point_cloud2.read_points_numpy(msg, field_names=fn)
                    self.margins = np.asarray(m, dtype=float).reshape(-1, len(HORIZONS))
                elif not getattr(self, "warned", False):
                    self.get_logger().warn(f"tracks_state has no {pre}* fields: no margin")
                    self.warned = True
            self.relaxed = None
            if self.p["relax"] != "none" and self.p["margin"] == "conformal":
                fn = tuple(f"rr{k}" for k in range(len(HORIZONS)))
                if all(f in [f_.name for f_ in msg.fields] for f in fn):
                    m = point_cloud2.read_points_numpy(msg, field_names=fn)
                    self.relaxed = np.asarray(m, dtype=float).reshape(-1, len(HORIZONS))
                elif not getattr(self, "warned_rr", False):
                    self.get_logger().warn("tracks_state has no rr* fields (old tracker?): "
                                           "relaxation off")
                    self.warned_rr = True

        def tick(self):
            if self.get_clock().now().nanoseconds == 0 or not self.goals:
                return
            try:
                tf = self.tf.lookup_transform(self.frame, f"{self.robot}/base_footprint", Time())
            except Exception:
                return                                   # mapper not started yet
            tr, q = tf.transform.translation, tf.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            state = (tr.x, tr.y, yaw)
            msg = Twist()
            if self.done:
                self.cmd.publish(msg)
                self.status.publish(String(data="done"))
                return
            goal = self.goals[self.gi]
            if self.track is not None:
                self.track.update(tr.x, tr.y)
                passed = min(self.track.passed(self.p["goal_tol"]), len(self.goals))
                end = self.track.P[-1]
                if passed == len(self.goals) and \
                        math.hypot(end[0] - tr.x, end[1] - tr.y) > self.p["goal_tol"]:
                    passed -= 1                  # the end itself must be reached
                reached = passed > self.gi
            else:
                reached = math.hypot(goal[0] - tr.x, goal[1] - tr.y) < self.p["goal_tol"]
            if reached:
                self.leg_start = (tr.x, tr.y)
                self.get_logger().info(f"goal {self.gi} {goal} reached (own estimate)")
                self.gi = passed if self.track is not None else self.gi + 1
                if self.gi == len(self.goals):
                    self.done = True
                    self.cmd.publish(msg)
                    self.status.publish(String(data="done"))
                    if self.log:                 # final row: all goals believed reached
                        t = self.get_clock().now().nanoseconds * 1e-9
                        self.log.write(f"{t:.3f},{self.gi},nan,nan,{tr.x:.3f},{tr.y:.3f},"
                                       f"{yaw:.4f},0,0,{len(self.tracks)},nan,0,0\n")
                        self.log.flush()
                    return
                goal = self.goals[self.gi]
            t0 = self.get_clock().now()
            w0 = _t.perf_counter()
            margins, hard_t, rho = self.margins, None, 0.0
            target, path_pts, w_leg, corr = goal, None, None, None
            if self.track is not None:
                target = self.track.carrot(self.p["path_lookahead"])
                horizon = self.p["v_max"] * self.p["T"] * self.p["dt"] + 1.0
                path_pts = self.track.ahead(horizon)
            elif self.p["goal_corridor"] > 0:
                a, b = np.array(self.leg_start), np.array(self.goals[self.gi])
                n = max(2, int(np.hypot(*(b - a)) / 0.25) + 1)
                path_pts = a[None] + np.linspace(0, 1, n)[:, None] * (b - a)[None]
                w_leg, corr = 0.0, self.p["goal_corridor"]
            if self.p["relax"] == "stuck":
                prog = (self.track.L - self.track.s if self.track is not None
                        else math.hypot(goal[0] - tr.x, goal[1] - tr.y))
                rho = self.monitor.update(t0.nanoseconds * 1e-9, self.gi, prog)
                margins = blend_margins(margins, self.relaxed, rho)
                hard_t = (1 - rho) * self.p["margin_hard_t"] + rho * self.p["relax_hard_t"]
            if self.p["gate"] == "closing":
                vel = (self.last_v * math.cos(yaw), self.last_v * math.sin(yaw))
                margins = gate_closing(state, vel, self.tracks, margins)
            ext = self.ext if self.ext is not None and len(self.ext) == len(self.tracks) else None
            (v, w), nominal, dmin = self.mppi.solve(state, target, self.grid, self.tracks,
                                                    margins, hard_t, ext, path_pts, w_leg, corr)
            self.last_v = float(v)
            ms = (_t.perf_counter() - w0) * 1000
            msg.linear.x, msg.angular.z = float(v), float(w)
            self.cmd.publish(msg)
            self.status.publish(String(data="running"))
            path = Path()
            path.header.frame_id = self.frame
            path.header.stamp = t0.to_msg()
            for x, y, _ in nominal:
                ps = PoseStamped()
                ps.header = path.header
                ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                ps.pose.position.z = 6.2          # drawn above the terrain map (top view)
                ps.pose.orientation.w = 1.0
                path.poses.append(ps)
            self.path_pub.publish(path)
            fp = PolygonStamped()
            fp.header.frame_id, fp.header.stamp = f"{self.robot}/base_footprint", t0.to_msg()
            for x, y in ((0.3, 0.275), (-0.3, 0.275), (-0.3, -0.275), (0.3, -0.275)):
                q = Point32()
                q.x, q.y, q.z = x, y, 6.3
                fp.polygon.points.append(q)
            self.fp_pub.publish(fp)
            if not self.trail or math.hypot(tr.x - self.trail[-1][0],
                                            tr.y - self.trail[-1][1]) > 0.2:
                self.trail.append((tr.x, tr.y))
                if len(self.trail) > 5000:
                    self.trail = self.trail[::2]
            if t0.nanoseconds * 1e-9 - self.t_viz > 1.0:      # 1 Hz is enough for these
                self.t_viz = t0.nanoseconds * 1e-9
                mi = (self.track.P.tolist() if self.track is not None
                      else [(0.0, 0.0)] + list(self.goals))
                for pub, pts in ((self.route_pub, mi), (self.trail_pub, self.trail)):
                    pm = Path()
                    pm.header.frame_id, pm.header.stamp = self.frame, t0.to_msg()
                    for x, y in pts:
                        ps = PoseStamped()
                        ps.header = pm.header
                        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                        ps.pose.position.z = 6.0      # above any terrain: never hidden
                        ps.pose.orientation.w = 1.0
                        pm.poses.append(ps)
                    pub.publish(pm)
            if self.log:
                t = t0.nanoseconds * 1e-9
                self.log.write(f"{t:.3f},{self.gi},{goal[0]:.3f},{goal[1]:.3f},{tr.x:.3f},"
                               f"{tr.y:.3f},{yaw:.4f},{v:.3f},{w:.3f},{len(self.tracks)},"
                               f"{dmin:.3f},{ms:.1f},{rho:.2f}\n")
                idx = np.linspace(0, len(nominal) - 1, 10).round().astype(int)
                self.plan_log.write(f"{t:.3f}," + ",".join(
                    f"{nominal[i][0]:.2f},{nominal[i][1]:.2f}" for i in idx) + "\n")
                if int(t * 10) % 20 == 0:
                    self.log.flush()
                    self.plan_log.flush()

    rclpy.init()
    node = MppiPlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        # rclpy can raise from take_message when SIGINT lands mid-callback at shutdown
        # (seen as "Unable to convert call argument '0'"); the log is complete by then
        print(f"[mppi_planner] stopped: {e}", flush=True)
    finally:
        if node.log:
            node.log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
