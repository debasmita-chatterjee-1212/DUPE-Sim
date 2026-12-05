"""Exact 2-D footprints of the robot and the agents, and signed clearance between them.

Robot: chassis 0.6 m long; wheels (r 0.1, 0.05 wide) at y = +-0.25 stick out to +-0.275, so the
footprint is a 0.6 x 0.55 m box. Vehicles are 1.0 x 0.6 m boxes along their heading;
pedestrians are cylinders of radius 0.25 m (as spawned by sim.launch.py).

Signed clearance: distance between the shapes, negative when they overlap (then minus the
penetration depth along the best separating axis).
"""
import math

import numpy as np

ROBOT_L, ROBOT_W = 0.6, 0.55
VEHICLE_L, VEHICLE_W = 1.0, 0.6
PED_R = 0.25
BOUND = {"robot": math.hypot(ROBOT_L, ROBOT_W) / 2, "vehicle": math.hypot(VEHICLE_L, VEHICLE_W) / 2,
         "pedestrian": PED_R}


def box(x, y, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = length / 2, width / 2
    return np.array([[x + c * dx - s * dy, y + s * dx + c * dy]
                     for dx, dy in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))])   # CCW


def _seg_dist(p, a, b):
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0.0, 1.0)
    return float(np.linalg.norm(p - (a + t * ab)))


def point_poly(p, poly):
    """Signed distance from point p to convex CCW polygon (negative inside)."""
    n = len(poly)
    d = min(_seg_dist(p, poly[i], poly[(i + 1) % n]) for i in range(n))
    inside = all((poly[(i + 1) % n][0] - poly[i][0]) * (p[1] - poly[i][1])
                 - (poly[(i + 1) % n][1] - poly[i][1]) * (p[0] - poly[i][0]) >= 0
                 for i in range(n))
    return -d if inside else d


def poly_poly(P, Q):
    """Signed distance between convex polygons (negative = penetration depth)."""
    best = float("inf")
    for A in (P, Q):
        for i in range(len(A)):
            e = A[(i + 1) % len(A)] - A[i]
            ax = np.array([-e[1], e[0]]) / max(np.linalg.norm(e), 1e-12)
            pp, qq = P @ ax, Q @ ax
            ov = min(pp.max(), qq.max()) - max(pp.min(), qq.min())
            if ov < 0:      # separated: true distance from vertex-edge pairs
                return min(min(_seg_dist(p, Q[j], Q[(j + 1) % len(Q)]) for p in P
                               for j in range(len(Q))),
                           min(_seg_dist(q, P[j], P[(j + 1) % len(P)]) for q in Q
                               for j in range(len(P))))
            best = min(best, ov)
    return -best


def clearance(rx, ry, ryaw, ax, ay, ayaw, kind):
    """Signed clearance between the robot footprint and one agent."""
    R = box(rx, ry, ryaw, ROBOT_L, ROBOT_W)
    if kind == "vehicle":
        return poly_poly(R, box(ax, ay, ayaw, VEHICLE_L, VEHICLE_W))
    return point_poly(np.array([ax, ay]), R) - PED_R


def clearance_series(rx, ry, ryaw, ax, ay, ayaw, kind, near=1.0):
    """Clearance along a trajectory. Exact where the bounding circles come within `near` m;
    elsewhere the bounding-circle distance (a lower bound, > near)."""
    circ = np.hypot(ax - rx, ay - ry) - BOUND["robot"] - BOUND.get(kind, 0.4)
    out = circ.copy()
    for i in np.flatnonzero(circ < near):
        out[i] = clearance(rx[i], ry[i], ryaw[i], ax[i], ay[i], ayaw[i], kind)
    return out
