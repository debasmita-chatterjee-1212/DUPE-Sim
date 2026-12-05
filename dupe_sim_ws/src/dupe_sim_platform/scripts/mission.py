#!/usr/bin/env python3
"""DUPE-Sim mission files: read, check, and build into the simulator's scenario format.

A mission file describes WHAT to simulate in user terms (terrain, weather, agents, the
robot's task, how to evaluate). build() turns it into the scenario + benchmark files the
simulator and the benchmark runner already use. Every number the simulator needs and the user
did not give comes from a documented default or preset below.

Schema (every section and key is optional except mission.goals or mission.path):

  name: my_mission                      # default: the file name
  terrain:
    shape: rolling                      # flat | gentle | rolling | rugged   (SHAPES)
    size: 64                            # side of the square terrain, m (32-128)
    seed: 7                             # which random terrain of that shape
    surface: gravel                     # base surface: gravel | grass | mud  (SURFACES)
    patches:                            # other surfaces on top, in order
      - {surface: mud, center: [-6, 8], radius: 5}
      - {surface: grass, min: [4, -32], max: [32, 32]}
  weather: dry                          # or:
  # weather: {rain: {start: 40, ramp: 10}}   rain from 40 s, ground fully wet 10 s later
  agents:
    pedestrians: 6                      # generated: half wander, half cross the area
    vehicles: 2                         # generated: one drives the area's edge, others lanes
    behaviour: reactive                 # reactive (step aside, vehicles brake) | ignore_robot
    area: 9                             # agents stay within +-area m of the start
    seed: 1                             # which layout
    extra: []                           # optional agents written out in the scenario format
  robot:
    model: dupe_ugv                     # only model in v0.1
  mission:
    goals: [[7, 5], [-7, 5], [0, -7]]   # reach these in order; or
    # path: [[8, 0], [8, 8]]            # follow start -> these points (cross-track error)
    time_limit: 150                     # s
  evaluate:
    runs: 20                            # simulated runs for the error report
    planner: B4                         # B1 | B3L | B4 | B4_b5  (PLANNERS)
    localization: onboard               # onboard (wheel-inertial + LiDAR) | perfect

Coordinates: metres, x east / y north, origin = the robot's start (centre of the terrain,
on a flat 3 m pad, facing +x).
"""
import difflib
import math
import os

import numpy as np
import yaml

# --- presets -----------------------------------------------------------------------------------
# Terrain shapes: height range (m) and roughness of the generated heightmap (gen_heightmap.py).
# rolling = the terrain every DUPE-Sim benchmark so far used.
SHAPES = {
    "flat":    {"size_z": 0.2, "roughness": 0.3, "about": "almost level ground, 0.2 m relief"},
    "gentle":  {"size_z": 1.5, "roughness": 0.4, "about": "low, smooth hills, 1.5 m relief"},
    "rolling": {"size_z": 3.0, "roughness": 0.5, "about": "hills with 3 m relief, the benchmark terrain"},
    "rugged":  {"size_z": 4.5, "roughness": 0.6, "about": "steep, broken ground, 4.5 m relief; the "
                                                        "robot may not climb every slope"},
}
# Surfaces: wheel slip compliance [lon, lat] dry and wet, rolling resistance, and how fast
# pedestrians / vehicles move on them (fraction of their speed, dry / wet). Calibrated values
# from docs/calibration.md (slip targets at 10 deg: gravel 2 -> 8 %, grass 5 -> 25 %,
# mud 25 -> 50 %).
SURFACES = {
    "gravel": {"dry": [0.08, 0.08], "wet": [0.32, 0.32], "rr": [0.03, 0.04],
               "ped": [1.0, 0.9], "veh": [1.0, 0.85]},
    "grass":  {"dry": [0.20, 0.20], "wet": [1.00, 1.00], "rr": [0.06, 0.08],
               "ped": [0.95, 0.85], "veh": [0.9, 0.7]},
    "mud":    {"dry": [1.00, 1.00], "wet": [2.00, 2.00], "rr": [0.15, 0.25],
               "ped": [0.6, 0.5], "veh": [0.4, 0.3]},
}
# Planners (dupe_sim_planning/mppi_planner.py); size_aware everywhere (b5 settings).
PLANNERS = {
    "B1":  {"margin": "none", "map_unc": "none", "size_aware": True,
            "about": "nominal: no safety margins around predicted agents"},
    "B3L": {"margin": "conformal", "map_unc": "cal", "margin_soft": 0.5, "margin_hard_t": 1.0,
            "size_aware": True,
            "about": "calibrated (conformal) margins; cautious, can stall in crowds"},
    # B4 for the platform = b5's B4 + a 3 m corridor around each goal leg + calmer relaxing
    # (waits 4 s before relaxing, relaxes over 4 s, returns to strict margins over 10 s), so
    # dense crowds give fewer stop-start loops (offline: largest leg deviation 7.2 -> 3.7 m,
    # same goals, no contacts). b5's B4 (the paper) is B4_b5.
    "B4":  {"margin": "conformal", "map_unc": "cal", "margin_soft": 0.5, "margin_hard_t": 1.0,
            "relax": "stuck", "gate": "closing", "size_aware": True,
            "goal_corridor": 3.0, "relax_window": 4.0, "relax_rate": 0.25, "relax_decay": 0.1,
            "about": "calibrated margins that relax while the robot is stuck (recommended)"},
    "B4_b5": {"margin": "conformal", "map_unc": "cal", "margin_soft": 0.5,
              "margin_hard_t": 1.0, "relax": "stuck", "gate": "closing", "size_aware": True,
              "about": "B4 exactly as in benchmark b5 (no goal corridor, faster relaxing)"},
}
LOCALIZATION = {"onboard": "wio", "perfect": "truth"}
REACTION = {"range": 4.0, "clearance": 1.2, "horizon": 3.0, "gain": 1.0, "fov_deg": 200,
            "veh_lat": 1.0}
PAD = 3.0            # flat spawn pad radius (m)
EDGE = 3.0           # keep goals / paths this far from the terrain edge (m)
PX = 513             # heightmap resolution

SCHEMA = {
    "name": None,
    "terrain": {"shape", "size", "seed", "surface", "patches"},
    "weather": None,
    "agents": {"pedestrians", "vehicles", "behaviour", "area", "seed", "extra"},
    "robot": {"model"},
    "mission": {"goals", "path", "time_limit"},
    "evaluate": {"runs", "planner", "localization"},
}


class MissionError(Exception):
    def __init__(self, errors, warnings=()):
        super().__init__("\n".join(errors))
        self.errors, self.warnings = list(errors), list(warnings)


def _suggest(word, options):
    m = difflib.get_close_matches(str(word), list(options), n=1, cutoff=0.5)
    return f" (did you mean '{m[0]}'?)" if m else ""


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _point(v):
    return isinstance(v, (list, tuple)) and len(v) == 2 and all(_num(c) for c in v)


# --- reading and checking ------------------------------------------------------------------------
def load(path):
    with open(path) as f:
        try:
            m = yaml.safe_load(f) or {}
        except yaml.YAMLError as e:
            raise MissionError([f"{path}: not valid YAML: {e}"])
    if not isinstance(m, dict):
        raise MissionError([f"{path}: expected sections like 'terrain:', 'mission:'"])
    m.setdefault("name", os.path.splitext(os.path.basename(path))[0])
    return m


def check(m):
    """Validate a mission dict. Returns (resolved mission with defaults, warnings); raises
    MissionError with every problem found (not just the first)."""
    E, W = [], []
    for k in m:
        if k not in SCHEMA:
            E.append(f"unknown section '{k}'{_suggest(k, SCHEMA)}")
    for sec, keys in SCHEMA.items():
        if keys and sec in m:
            if not isinstance(m[sec], dict):
                E.append(f"{sec}: expected keys like {sorted(keys)}")
                continue
            for k in m[sec]:
                if k not in keys:
                    E.append(f"{sec}.{k}: unknown key{_suggest(k, keys)}")

    r = {"name": str(m.get("name", "mission"))}
    if not r["name"].replace("_", "").replace("-", "").isalnum():
        E.append(f"name '{r['name']}': use letters, digits, - and _ only")

    # terrain
    t = m.get("terrain") or {}
    t = t if isinstance(t, dict) else {}
    shape = t.get("shape", "rolling")
    if shape not in SHAPES:
        E.append(f"terrain.shape: '{shape}' is not one of {', '.join(SHAPES)}"
                 f"{_suggest(shape, SHAPES)}")
    size = t.get("size", 64)
    if not _num(size) or not 32 <= size <= 128:
        E.append(f"terrain.size: {size!r} must be a number of metres from 32 to 128")
        size = 64
    seed = t.get("seed", 7)
    if not isinstance(seed, int):
        E.append(f"terrain.seed: {seed!r} must be a whole number")
        seed = 7
    surface = t.get("surface", "gravel")
    if surface not in SURFACES:
        E.append(f"terrain.surface: '{surface}' is not one of {', '.join(SURFACES)}"
                 f"{_suggest(surface, SURFACES)}")
    half = size / 2.0
    patches = []
    for i, p in enumerate(t.get("patches") or []):
        where = f"terrain.patches[{i}]"
        if not isinstance(p, dict):
            E.append(f"{where}: expected {{surface: ..., center: [x, y], radius: r}} or "
                     "{surface: ..., min: [x, y], max: [x, y]}")
            continue
        for k in p:
            if k not in ("surface", "center", "radius", "min", "max"):
                E.append(f"{where}.{k}: unknown key"
                         f"{_suggest(k, ('surface', 'center', 'radius', 'min', 'max'))}")
        s = p.get("surface")
        if s not in SURFACES:
            E.append(f"{where}.surface: '{s}' is not one of {', '.join(SURFACES)}"
                     f"{_suggest(s, SURFACES)}")
        if "center" in p or "radius" in p:
            if not _point(p.get("center")) or not _num(p.get("radius")) or p["radius"] <= 0:
                E.append(f"{where}: a circle needs center: [x, y] and radius > 0")
                continue
            patches.append({"surface": s, "shape": "circle", "center": list(p["center"]),
                            "radius": float(p["radius"])})
        elif "min" in p or "max" in p:
            if not (_point(p.get("min")) and _point(p.get("max"))) or \
                    p["min"][0] >= p["max"][0] or p["min"][1] >= p["max"][1]:
                E.append(f"{where}: a rectangle needs min: [x, y] < max: [x, y]")
                continue
            patches.append({"surface": s, "shape": "rect", "min": list(p["min"]),
                            "max": list(p["max"])})
        else:
            E.append(f"{where}: give center + radius (circle) or min + max (rectangle)")
    r["terrain"] = {"shape": shape, "size": float(size), "seed": seed, "surface": surface,
                    "patches": patches}
    if shape == "rugged":
        W.append("terrain.shape rugged: some slopes may be too steep for the robot; goals on "
                 "them may be unreachable in any run")

    # weather
    w = m.get("weather", "dry")
    rain = None
    if w in (None, "dry"):
        pass
    elif w == "rain":
        rain = {"start": 0.0, "ramp": 10.0}
    elif isinstance(w, dict) and set(w) <= {"rain"} and isinstance(w.get("rain"), dict):
        rw = w["rain"]
        for k in rw:
            if k not in ("start", "ramp"):
                E.append(f"weather.rain.{k}: unknown key{_suggest(k, ('start', 'ramp'))}")
        rain = {"start": rw.get("start", 0.0), "ramp": rw.get("ramp", 10.0)}
        for k in ("start", "ramp"):
            if not _num(rain[k]) or rain[k] < 0:
                E.append(f"weather.rain.{k}: {rain[k]!r} must be seconds >= 0")
    else:
        E.append("weather: write 'dry', 'rain', or {rain: {start: 40, ramp: 10}}")
    r["weather"] = {"rain": rain}

    # mission
    ms = m.get("mission") or {}
    ms = ms if isinstance(ms, dict) else {}
    goals, path = ms.get("goals"), ms.get("path")
    if (goals is None) == (path is None):
        E.append("mission: give either goals: [[x, y], ...] (reach in order) or "
                 "path: [[x, y], ...] (follow it)")
    pts = goals if goals is not None else path
    kind = "goals" if goals is not None else "path"
    if pts is not None:
        if not isinstance(pts, list) or not pts or not all(_point(q) for q in pts):
            E.append(f"mission.{kind}: expected a list of [x, y] points in metres")
            pts = []
        elif kind == "path" and len(pts) < 2:
            E.append("mission.path: needs at least 2 points")
        lim = half - EDGE
        for i, q in enumerate(pts):
            if _point(q) and (abs(q[0]) > lim or abs(q[1]) > lim):
                E.append(f"mission.{kind}[{i}] {q}: outside the drivable area "
                         f"(|x|, |y| <= {lim:g} m on a {size:g} m terrain)")
    tl = ms.get("time_limit", 150)
    if not _num(tl) or not 20 <= tl <= 1800:
        E.append(f"mission.time_limit: {tl!r} must be seconds from 20 to 1800")
        tl = 150
    if rain and _num(rain["start"]) and rain["start"] >= tl:
        W.append(f"weather.rain.start {rain['start']} s is after the time limit {tl} s: "
                 "it will never rain")
    if pts:
        length = sum(math.dist(a, b) for a, b in zip([[0, 0]] + pts[:-1], pts)
                     if _point(a) and _point(b))
        if length / 0.6 > tl:          # robot cruises at ~0.6 m/s at best
            W.append(f"mission: {length:.0f} m at the robot's ~0.6 m/s cruise needs "
                     f"~{length / 0.6:.0f} s, more than time_limit {tl} s")
    r["mission"] = {"kind": kind, "points": [list(map(float, q)) for q in (pts or [])
                                             if _point(q)], "time_limit": float(tl)}

    # agents
    ag = m.get("agents") or {}
    ag = ag if isinstance(ag, dict) else {}
    n_p, n_v = ag.get("pedestrians", 0), ag.get("vehicles", 0)
    if not isinstance(n_p, int) or not 0 <= n_p <= 30:
        E.append(f"agents.pedestrians: {n_p!r} must be a whole number from 0 to 30")
        n_p = 0
    if not isinstance(n_v, int) or not 0 <= n_v <= 10:
        E.append(f"agents.vehicles: {n_v!r} must be a whole number from 0 to 10")
        n_v = 0
    beh = ag.get("behaviour", "reactive")
    if beh not in ("reactive", "ignore_robot"):
        E.append(f"agents.behaviour: '{beh}' must be reactive or ignore_robot"
                 f"{_suggest(beh, ('reactive', 'ignore_robot'))}")
    area = ag.get("area", min(9.0, half - EDGE))
    if not _num(area) or not 4 <= area <= half - 1:
        E.append(f"agents.area: {area!r} must be metres from 4 to {half - 1:g} "
                 f"(agents stay within +-area of the start)")
        area = min(9.0, half - EDGE)
    aseed = ag.get("seed", 1)
    if not isinstance(aseed, int):
        E.append(f"agents.seed: {aseed!r} must be a whole number")
        aseed = 1
    extra = ag.get("extra") or []
    if not isinstance(extra, list) or not all(isinstance(e, dict) and "name" in e
                                              for e in extra):
        E.append("agents.extra: expected a list of agents in the scenario format "
                 "(each with at least a name)")
        extra = []
    if n_p + n_v + len(extra) > 0 and (n_p + n_v) / (2 * area) ** 2 > 0.15:
        W.append(f"agents: {n_p + n_v} agents in {(2 * area) ** 2:.0f} m2 is very dense; "
                 "expect the robot to stall often")
    r["agents"] = {"pedestrians": n_p, "vehicles": n_v, "behaviour": beh, "area": float(area),
                   "seed": aseed, "extra": extra}

    # robot
    rob = m.get("robot") or {}
    model = rob.get("model", "dupe_ugv") if isinstance(rob, dict) else None
    if model != "dupe_ugv":
        E.append(f"robot.model: '{model}': only dupe_ugv in this version (own robot models "
                 "are planned)")
    r["robot"] = {"model": "dupe_ugv"}

    # evaluate
    ev = m.get("evaluate") or {}
    ev = ev if isinstance(ev, dict) else {}
    runs = ev.get("runs", 20)
    if not isinstance(runs, int) or not 1 <= runs <= 200:
        E.append(f"evaluate.runs: {runs!r} must be a whole number from 1 to 200")
        runs = 20
    elif runs < 20:
        W.append(f"evaluate.runs {runs}: below 20 runs the report cannot give a 95 % bound "
                 "from the observed runs alone")
    pl = ev.get("planner", "B4")
    if pl not in PLANNERS:
        E.append(f"evaluate.planner: '{pl}' is not one of {', '.join(PLANNERS)}"
                 f"{_suggest(pl, PLANNERS)}")
    loc = ev.get("localization", "onboard")
    if loc not in LOCALIZATION:
        E.append(f"evaluate.localization: '{loc}' must be onboard or perfect"
                 f"{_suggest(loc, LOCALIZATION)}")
    r["evaluate"] = {"runs": runs, "planner": pl, "localization": loc}

    if E:
        raise MissionError(E, W)
    return r, W


# --- building ------------------------------------------------------------------------------------
def gen_agents(a, rng):
    """Agents in the scenario format from the counts, deterministic in agents.seed."""
    A = a["area"]
    out = []
    n_walk = (a["pedestrians"] + 1) // 2
    n_cross = a["pedestrians"] - n_walk
    for i in range(n_walk):
        for _ in range(1000):
            x, y = rng.uniform(-A + 1, A - 1, 2)
            if math.hypot(x, y) > PAD:          # not on the robot's start pad
                break
        out.append({"name": f"ped_walk_{i + 1}", "type": "pedestrian", "motion": "random_walk",
                    "speed": round(float(rng.uniform(0.8, 1.2)), 2),
                    "start": [round(float(x), 2), round(float(y), 2)],
                    "seed": int(rng.integers(1, 10_000)), "turn_sigma_deg": 40})
    for i in range(n_cross):
        off = round(float(rng.uniform(-A + 1, A - 1)), 2)
        e = A - 1
        a0, a1 = (-e, e) if rng.random() < 0.5 else (e, -e)
        wps = [[off, a0], [off, a1]] if i % 2 == 0 else [[a0, off], [a1, off]]
        out.append({"name": f"ped_cross_{i + 1}", "type": "pedestrian", "motion": "waypoints",
                    "speed": round(float(rng.uniform(0.8, 1.2)), 2), "waypoints": wps})
    for i in range(a["vehicles"]):
        if i == 0:
            e = A - 1
            loop = [[e, -e], [e, e], [-e, e], [-e, -e]]
            if rng.random() < 0.5:
                loop = loop[::-1]
            out.append({"name": "veh_loop_1", "type": "vehicle", "motion": "waypoints",
                        "speed": round(float(rng.uniform(0.8, 1.1)), 2), "waypoints": loop})
        else:
            off = round(float(rng.uniform(-A + 2, A - 2)), 2)
            e = A - 1
            wps = [[-e, off], [e, off]] if i % 2 == 1 else [[off, -e], [off, e]]
            out.append({"name": f"veh_lane_{i}", "type": "vehicle", "motion": "waypoints",
                        "speed": round(float(rng.uniform(0.7, 1.0)), 2), "waypoints": wps})
    return out + list(a["extra"])


def to_scenario(r):
    """Resolved mission -> scenario dict (dupe_sim_gazebo scenario format)."""
    t, ms, a, ev = r["terrain"], r["mission"], r["agents"], r["evaluate"]
    used = {t["surface"]} | {p["surface"] for p in t["patches"]}
    terrain = {"base_class": t["surface"],
               "classes": {s: SURFACES[s] for s in SURFACES if s in used}}
    regions = []
    for p in t["patches"]:
        reg = {"class": p["surface"], "shape": p["shape"]}
        reg.update({k: p[k] for k in ("center", "radius", "min", "max") if k in p})
        regions.append(reg)
    if regions:
        terrain["regions"] = regions
    if r["weather"]["rain"]:
        rw = r["weather"]["rain"]
        terrain["events"] = [{"type": "rain", "t_start": float(rw["start"]),
                              "ramp_s": float(rw["ramp"]), "shape": "all"}]
    sh = SHAPES[t["shape"]]
    sc = {
        "name": r["name"],
        "duration": ms["time_limit"],
        "goals": ms["points"],
        "terrain": terrain,
        "terrain_shape": {"px": PX, "seed": t["seed"], "size_xy": t["size"],
                          "size_z": sh["size_z"], "roughness": sh["roughness"]},
        "localization": LOCALIZATION[ev["localization"]],
        "planner": {k: v for k, v in PLANNERS[ev["planner"]].items() if k != "about"},
        "mission": {"kind": ms["kind"], "points": ms["points"]},
        "coupling": {"agents_follow_terrain": True, "agent_speed_from_terrain": True,
                     "rolling_resistance": True},
    }
    agents = gen_agents(a, np.random.default_rng(a["seed"]))
    if agents:
        sc["agents"] = agents
        sc["agent_bounds"] = a["area"]
        if a["behaviour"] == "reactive":
            sc["agent_reaction"] = dict(REACTION)
    return sc


def bench_name(r):
    return f"mission_{r['name']}"


def to_benchmark(r, scen_path):
    ev = r["evaluate"]
    return {
        "name": bench_name(r),
        "planners": {ev["planner"]: {k: v for k, v in PLANNERS[ev["planner"]].items()
                                     if k != "about"}},
        "scenarios": {scen_path: {}},
        "localization": [LOCALIZATION[ev["localization"]]],
        "seeds": list(range(1, ev["runs"] + 1)),
        "duration": r["mission"]["time_limit"],
        "agent_speed_jitter": 0.1,
        "goal_tol_eval": 0.75,
        "max_attempts": 2,
        "timeout_extra_s": 240,
    }


def mission_dir(r):
    return os.path.expanduser(f"~/dupe_sim_logs/missions/{r['name']}")


def build(path, out_dir=None):
    """Check and build a mission file. Returns (resolved, scenario path, benchmark path,
    warnings). Files go to ~/dupe_sim_logs/missions/<name>/ unless out_dir is given."""
    r, W = check(load(path))
    d = out_dir or mission_dir(r)
    os.makedirs(d, exist_ok=True)
    sc = to_scenario(r)
    sp = os.path.join(d, f"{r['name']}.yaml")
    with open(sp, "w") as f:
        f.write(f"# built by dupe_sim from {os.path.abspath(path)}; do not edit (rebuild)\n")
        yaml.safe_dump(sc, f, sort_keys=False, default_flow_style=None)
    bp = os.path.join(d, "benchmark.yaml")
    with open(bp, "w") as f:
        f.write("# built by dupe_sim; runs the mission evaluate.runs times\n")
        yaml.safe_dump(to_benchmark(r, sp), f, sort_keys=False, default_flow_style=None)
    with open(os.path.join(d, "mission.yaml"), "w") as f:
        f.write(f"# resolved mission (defaults filled in) from {os.path.abspath(path)}\n")
        yaml.safe_dump(r, f, sort_keys=False, default_flow_style=None)
    return r, sp, bp, W


def describe(r):
    """Plain-language summary of a resolved mission."""
    t, w, a, ms, ev = r["terrain"], r["weather"], r["agents"], r["mission"], r["evaluate"]
    lines = [f"Mission '{r['name']}'",
             f"  terrain   {t['size']:g} x {t['size']:g} m, {t['shape']} "
             f"({SHAPES[t['shape']]['about']}), seed {t['seed']}; {t['surface']}"
             + (", patches: " + ", ".join(p["surface"] for p in t["patches"])
                if t["patches"] else "")]
    if w["rain"]:
        lines.append(f"  weather   rain from {w['rain']['start']:g} s, ground fully wet "
                     f"{w['rain']['ramp']:g} s later")
    else:
        lines.append("  weather   dry")
    n = a["pedestrians"] + a["vehicles"] + len(a["extra"])
    if n:
        lines.append(f"  agents    {a['pedestrians']} pedestrians, {a['vehicles']} vehicles"
                     + (f", {len(a['extra'])} extra" if a["extra"] else "")
                     + f" within +-{a['area']:g} m, "
                     + ("reacting to the robot" if a["behaviour"] == "reactive"
                        else "ignoring the robot") + f" (layout seed {a['seed']})")
    else:
        lines.append("  agents    none")
    pts = ms["points"]
    length = sum(math.dist(p, q) for p, q in zip([[0, 0]] + pts[:-1], pts))
    lines.append(f"  mission   {'reach ' + str(len(pts)) + ' goals in order' if ms['kind'] == 'goals' else 'follow a ' + str(len(pts)) + '-point path'}"
                 f", {length:.0f} m from the start, time limit {ms['time_limit']:g} s")
    lines.append(f"  evaluate  {ev['runs']} runs, planner {ev['planner']} "
                 f"({PLANNERS[ev['planner']]['about']}), {ev['localization']} localisation")
    return "\n".join(lines)
