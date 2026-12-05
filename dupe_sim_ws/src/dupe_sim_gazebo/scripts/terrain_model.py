"""Python mirror of the terrain plugin's ground truth: height, slope and wetness.

Used by simulator-side ROS nodes (e.g. lidar_weather.py) that need to know what the ground
is like where a LiDAR beam lands. Matches TerrainDynamics.cc: same height grid file, same
image-to-world mapping (~/.dupe_sim/heightmap_mapping.yaml), same wetness ramps.
"""
import os

import numpy as np
import yaml

MAPPING_FILE = os.path.expanduser("~/.dupe_sim/heightmap_mapping.yaml")


class HeightGrid:
    """Terrain height from the raw grid written by make_terrain_world.py (--height-out).
    Without a grid (ramp / flat worlds) the ground is the plane z = 0."""

    def __init__(self, path="", mapping_file=MAPPING_FILE):
        self.valid = False
        if not path or not os.path.exists(path):
            return
        with open(path, "rb") as f:
            n = int(np.frombuffer(f.read(4), "<i4")[0])
            size_xy = float(np.frombuffer(f.read(8), "<f8")[0])
            self.h = np.frombuffer(f.read(), "<f4").reshape(n, n).astype(np.float64)
        m = {"spacing": "n", "flip_x": False, "flip_y": True, "transpose": False}
        if os.path.exists(mapping_file):
            with open(mapping_file) as f:
                m.update({k: v for k, v in (yaml.safe_load(f) or {}).items() if k in m})
        self.n = n
        self.spacing = size_xy / (n if m["spacing"] == "n" else n - 1)
        self.flip_x, self.flip_y, self.transpose = m["flip_x"], m["flip_y"], m["transpose"]
        self.half = self.spacing * (n - 1) / 2.0
        self.valid = True

    def height(self, x, y):
        x = np.asarray(x, dtype=np.float64)
        y = np.asarray(y, dtype=np.float64)
        if not self.valid:
            return np.zeros(np.broadcast(x, y).shape)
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

    def normal(self, x, y, d=0.15):
        """Unit upward surface normal(s), shape (N, 3)."""
        gx = (self.height(x + d, y) - self.height(x - d, y)) / (2 * d)
        gy = (self.height(x, y + d) - self.height(x, y - d)) / (2 * d)
        nrm = np.column_stack([-gx, -gy, np.ones_like(gx)])
        return nrm / np.linalg.norm(nrm, axis=1, keepdims=True)


def _contains(spec, x, y):
    shape = spec.get("shape", "all")
    if shape == "circle":
        cx, cy = spec["center"]
        return np.hypot(x - cx, y - cy) <= spec["radius"]
    if shape == "rect":
        (x0, y0), (x1, y1) = spec["min"], spec["max"]
        return (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)
    return np.ones(np.broadcast(x, y).shape, dtype=bool)


class Weather:
    """Rain events from a scenario's `terrain.events` (same ramps as the plugin).

    wetness(x, y, t): ground wetness 0..1 (ramps from t_start over ramp_s, stays).
    rain(x, y, t): falling-rain intensity 0..1 at a place; same ramp, and 0 again after
    the event's optional t_end (ground stays wet: the plugin has no drying yet).
    """

    def __init__(self, scenario):
        self.events = [e for e in (scenario.get("terrain") or {}).get("events", [])
                       if e.get("type", "rain") == "rain"]

    def _level(self, e, x, y, t, stop):
        x = np.asarray(x, dtype=np.float64)
        y = np.asarray(y, dtype=np.float64)
        ramp = max(1e-3, float(e.get("ramp_s", 1.0)))
        lvl = np.clip((t - float(e["t_start"])) / ramp, 0.0, 1.0)
        if stop and "t_end" in e and t >= float(e["t_end"]):
            lvl = 0.0
        return np.where(_contains(e, x, y), lvl, 0.0)

    def wetness(self, x, y, t):
        out = np.zeros(np.broadcast(np.asarray(x), np.asarray(y)).shape)
        for e in self.events:
            out = np.maximum(out, self._level(e, x, y, t, stop=False))
        return out

    def rain(self, x, y, t):
        out = np.zeros(np.broadcast(np.asarray(x), np.asarray(y)).shape)
        for e in self.events:
            out = np.maximum(out, self._level(e, x, y, t, stop=True))
        return out
