# DUPE-Sim platform (v0.1, in progress)

Goal: a user describes a mission in one file (terrain, weather, agents, the robot's task),
then watches one run or runs it many times and gets the errors to expect.

## M1: mission files (done)

Package `dupe_sim_platform`:
- `scripts/mission.py` reads and checks mission files and builds them into the simulator's
  own formats.
- `scripts/dupe_sim.py` is the command-line tool.
- `missions/` holds the examples and a fully commented template.

```bash
alias dupe_sim="ros2 run dupe_sim_platform dupe_sim.py"   # once, in ~/.bashrc
dupe_sim examples
dupe_sim new trial --example crowd_reactive
dupe_sim check trial.yaml        # every problem at once, with "did you mean ...?"
dupe_sim build trial.yaml        # scenario + benchmark + preview.png
dupe_sim run trial.yaml --view   # one run, Gazebo window
dupe_sim run trial.yaml          # evaluate.runs headless runs (benchmark runner)
dupe_sim presets                 # terrain shapes, surfaces, planners
```

**Mission format.** The schema is in mission.py's docstring and in `missions/template.yaml`.
Presets:
- **Terrain shapes:** flat, gentle, rolling (the benchmark terrain) and rugged. Each sets the
  relief and roughness of the generated heightmap.
- **Surfaces:** gravel, grass and mud, with the calibrated slip values.
- **Agents:** generated from counts (half wander, half cross; one vehicle loops the area's
  edge, the rest drive lanes). They are reactive or ignore the robot, and the layout is
  seeded.
- **Planners:** B1, B3L and B4, with b5 settings (size_aware).
- **Localisation:** onboard (wheel-inertial + LiDAR) or perfect.

**Checks.**
- Errors: unknown keys (with suggestions), value ranges, goals and paths inside the drivable
  area.
- Warnings:
  - rain after the time limit
  - a route too long for the time limit
  - very dense agents
  - fewer than 20 runs
  - steep slopes on the route or at a goal (measured on the actual heightmap at build time)

**Build output** goes to `~/dupe_sim_logs/missions/<name>/`: the scenario, `benchmark.yaml`,
the resolved mission and `preview.png` (a top-down hillshade with surfaces, agent routes and
the goals or path). Multi-run results go to `~/dupe_sim_logs/bench/mission_<name>/`.

**Simulator changes for M1.**
- The scenario key `terrain_shape: {px, seed, size_xy, size_z, roughness}` overrides
  sim.launch.py's terrain arguments. There is a new launch argument, `roughness`.
- Height grids, worlds and heightmap PNGs are named by every shape parameter, keeping the old
  names for the default 64 m / 3 m / 0.5 terrain, so terrains never share files.
- bench_run.py:
  - accepts a scenario given as a .yaml path (the runs are labelled by its file name);
  - takes the height grid from the scenario's terrain_shape, generating the grid if it is
    missing (a missing grid would silently mean flat ground to the evaluators);
  - accepts an optional `out_dir`.

## M2: path following (done)

A mission with `path: [[x, y], ...]` is now followed as a path, not driven point to point.

**Planner (mppi_planner.py).** A `PathTracker` keeps the progress s along the polyline start
→ points.
- s is the projection of the robot onto the path, searched within [s − 0.5, s + 3] m and
  never decreasing, so loops and crossings do not jump.
- The MPPI target is the point `path_lookahead` = 1.5 m ahead, and each rollout pays
  `w_path` = 10 × (distance to the path ahead)².
- A vertex is passed when s passes it, and the mission ends at the path's end.
- The B4 relaxation uses the remaining path length as its progress measure.

**Tuning (offline harness, 72 m square loop with 90° corners, no agents):**

| setting | mean | 95 % | max |
|---|---|---|---|
| goal-to-goal (old) | 0.09 m | 0.37 m | 0.56 m |
| w_path 10, lookahead 1.5 | 0.03 m | 0.12 m | 0.31 m |

The time cost is about 5 %. With 8 agents, B1 still completes the loop; B4 strays further
around the agents, as expected.

**Evaluation.** `path_eval.py` computes the cross-track error of the TRUE pose (mean, 95 %,
max) and the share of the path covered, until the planner reports done. bench_run.py adds
`path_xte_mean`, `path_xte_p95`, `path_xte_max` and `path_done_pct` for path missions, and
`dupe_sim run --view` prints them after a path run. For goal missions it adds
`route_dev_max` / `route_dev_mean`: the largest / average distance of the true robot from the
straight route start -> goal 1 -> goal 2 ..., shown as the "Detour from the route" card
(added after calmer B4: worst detour 6.8 -> 4.1 m, runs over 4 m 7 -> 2 of 20 on `trial`).

## M3: expected-error report (done)

`dupe_sim run mission.yaml` (headless) writes `~/dupe_sim_logs/missions/<name>/report.html`
when the runs finish. `dupe_sim report mission.yaml` rewrites it from the runs so far. The
report (report.py) is one self-contained file with no internet needed and the preview
embedded. It has:
- an "In short" list in plain language;
- cards for completion, time, distance from the path, the robot's own position error, map
  error, contacts and closest approach, and disruption to people. Each card has a dot strip
  of every run, with a hover value and the 95 % bound;
- a table of every run;
- a method and limits section.

**Statistics.**
- **Error bounds** are distribution-free (split conformal with no model): the
  ⌈0.95·(N+1)⌉-th smallest of N exchangeable runs bounds a new run with ≥ 95 % probability,
  which needs N ≥ 19.
- **Success** uses a 95 % Wilson interval.
- **Robot-caused contacts** use an exact 95 % Poisson upper limit (0 in N runs → ≈ 3/N per run).

## M4: seeing runs (done)

- **Replay** (replay.py): a top-down animation of a run from its logs. It shows the truth
  (robot, pedestrians, vehicles, trail) and the robot's belief together: its own pose
  estimate, the agents it tracks, each with its predicted position in 1 s and the
  calibrated 95 % zone, and its plan. The plan comes from the new `plan_<id>.csv` log
  (mppi_planner, 10 points of the nominal rollout per step), so it is available for runs
  from now on. The player has play / pause, 1–8× speed, a time slider, layer toggles, and
  a HUD showing time, speed, own position error and B4 relaxation. It is self-contained
  HTML + canvas; the background is a muted hillshade with the surfaces.
  - **In the report:** a "Watch a run" section with every run in a selector; the worst run
    (failed, then robot-caused contacts, then largest deviation) is selected first.
  - `dupe_sim replay mission.yaml --run 18 [--video] [--speed 4]` writes a one-run page
    and, with `--video`, an MP4 (ffmpeg) or a GIF.
  - `dupe_sim run ... --view` writes a replay of the run when it ends.
- **Belief panel** (`--view --belief`): RViz next to Gazebo, showing the robot's own map
  (colour = height), its LiDAR points, the tracked agents (blue) with velocity arrows and
  1 s predicted zones (orange discs; new markers in object_tracker), its plan (green) and
  its pose. Top-down view following the robot. Config in `rviz/belief.rviz`.

## Map clean-up (agents out of the terrain map)

The elevation mapper subscribes to `/<robot>/tracks_state` and does not fuse LiDAR points
lying within max(0.5 m, ext + 0.25 m) of a tracked agent, with the agent predicted to the
scan time and tracks older than 0.6 s ignored (`mask_agents`, `mask_pad`, `mask_min`,
`mask_max_age`). Before this, people and vehicles left traces along their routes in the
robot's own terrain map (visible in the belief panel). Agents the tracker has not yet
confirmed can still leave a brief mark.

## Calmer B4 in crowds (platform preset)

A crowd-mission replay showed B4 looping between goals: 6.4 m off the straight leg, with
margins relaxed 66 % of the time, in repeated stop–relax–move–blocked cycles. The
platform's `B4` preset now adds:
- `goal_corridor` 3.0: the path corridor cost around each goal leg, from where the robot
  reached the previous goal to the current one. It has no pull towards the leg inside the
  corridor. The planner default is 0 (off), so b1–b5 are unchanged.
- slower relaxing: `relax_window` 4 s (was 3), `relax_rate` 0.25 /s (was 0.5, so 4 s to
  fully relaxed) and `relax_decay` 0.1 /s (was 0.2, so it stays relaxed longer once moving).

Offline harness, reactive crowd, 12 seeds: all goals reached for both versions; largest
leg deviation 7.2 → 3.7 m (median 4.0 → 3.1 m); 0 contacts for both. `B4_b5` keeps the
exact b5 settings for reproducing the paper.

## M5: Docker (done)
Image built and tested on WSL2: headless runs at native speed, report, GUI through WSLg.
See docker.md.

## Documentation (done)
- README.md: overview and quick start.
- docs/install.md: native and Docker installation, calibration, troubleshooting.
- docs/missions.md: mission reference.
- docs/metrics.md: what the report means.
- The default calibration files ship in `dupe_sim_platform/config/`, and `dupe_sim` installs
  them on first use, so a fresh clone runs without the calibration steps.

## Next (release)
- LICENSE file, CITATION.cff with the real repository URL, image on a registry
  (ghcr.io).
- Fresh-machine test of install.md (native and Docker).
