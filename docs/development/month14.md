# Month 14: benchmark runner (conditions x seeds, unattended, resumable)

## What it does

`bench_run.py <benchmark>` reads a benchmark file, launches every planner x scenario x
localisation x seed combination headless, one after another, scores each with `nav_eval`,
`emap_eval` and `track_eval`, and appends one row per run to `results.csv`.

- Resumable: the same command again skips finished runs (Ctrl-C or a crash loses at most the
  run in progress). `--retry-failed` re-runs failed ones; `--rescore` re-scores existing logs
  after an evaluator change, without launching anything.
- Robust: each run gets its own process group and a wall-clock timeout; leftover `gz sim` and
  bridge processes are killed between runs; a run whose logs are missing or short is re-launched
  once (`max_attempts`). The known shutdown crashes (gz -11, bridge malloc abort) don't count as
  failures: success is decided from the logs.
- Order: seeds outermost, so a half-finished benchmark already covers every condition once.

## What a seed changes

Nuisance randomness only (the condition stays the same):
- LiDAR weather noise, dropouts and clutter (`lidar.seed`);
- MPPI sampling (`planner.seed`);
- agent speeds x U(0.9, 1.1) and random-walk seeds.

Gazebo/ROS timing adds its own run-to-run variation. Each run's seeded scenario is saved
in `scen/<run id>/`.

## Files

| | |
| --- | --- |
| `dupe_sim_evaluation/benchmarks/b1.yaml` | B1 x 4 nav scenarios x {wio, truth} x seeds 1-3 = 24 runs (~2 h) |
| `dupe_sim_evaluation/benchmarks/smoke.yaml` | 2 short runs (~5 min), to test the runner |
| `~/dupe_sim_logs/bench/<name>/results.csv` | one row per run: condition, seed, status, metrics |
| `~/dupe_sim_logs/bench/<name>/runs/` | the runs' own logs (`run_`, `nav_`, `emap_`, `tracks_` + run id) |
| `~/dupe_sim_logs/bench/<name>/launch/<id>.log` | full launch output per run |
| `~/dupe_sim_logs/bench/<name>/summary*.md` | tables from `bench_summary.py` |

Scenario factors (`weather`, `agents`) are declared in the benchmark file, so
`bench_summary.py b1 --by weather,localization` gives main-effect tables directly.

Metrics per run: goals reached / believed, full success, completion time, path, speed, miss,
drift %, worst own-pose error, contact, clearance, max roll/pitch, steep time, stuck time; map
drift, near and robot-relative RMSE, 2sig calibration, sigma; tracker recall (all / visible),
visibility, false tracks/s, position RMSE, 2sig, ID switches.

The evaluators now find a run's sibling logs in the run's own directory (not only
`~/dupe_sim_logs`) and return their numbers, so the runner can call them directly.

## Run

```bash
ros2 run dupe_sim_evaluation bench_run.py smoke                # 5-min check of the runner
ros2 run dupe_sim_evaluation bench_summary.py smoke
ros2 run dupe_sim_evaluation bench_run.py b1                   # ~2 h, unattended
ros2 run dupe_sim_evaluation bench_summary.py b1
ros2 run dupe_sim_evaluation bench_summary.py b1 --by weather,localization
```

## Results: b1, seeds 1-3 (2026-11-30)

By weather x localisation (mean ± 95 % CI, n = 6 per row):

| weather | loc | goals /4 | full success | drift % | worst pose err | map rel. RMSE | map 2sig | track 2sig |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| dry | truth | 4.0 ± 0.0 | 100 % | 0.1 | 0.08 m | 3.5 cm | 99 % | 48 % |
| dry | wio | 4.0 ± 0.0 | 100 % | 0.2 | 0.19 m | 3.7 cm | 91 % | 48 % |
| rain | truth | 3.3 ± 0.9 | 50 % | 0.0 | 0.07 m | 5.8 cm | 96 % | 44 % |
| rain | wio | 2.8 ± 0.4 | 0 % | 5.2 | 3.05 m | 16.1 cm | 36 % | 42 % |

Findings:
1. Weather dominates the outcome, and localisation matters only in rain (an interaction). In the
   dry, own localisation costs nothing. In rain, even the oracle fails half the runs (wet-mud
   trafficability), and own localisation then removes every full success (2.8 vs 3.3 goals).
2. The map's overconfidence in rain comes from pose error, not from LiDAR noise: with the true pose
   the rain map is calibrated (2sig 96 %), with its own pose only 36 %. Map sigma does not include
   pose uncertainty. This points the conformal-calibration work at pose-induced error and at
   per-condition calibration.
3. The tracker is overconfident in every condition (2sig 42-48 % vs 95 % nominal), with or without rain.
4. Contacts: the first scoring used bounding circles (robot r 0.36 m, vehicle r 0.58 m), which
   overstate overlap for boxes. It reported one contact run each in agents_dry/wio,
   agents_rain/truth and agents_rain/wio (min clearance -0.21 to -0.51 m). These are re-scored
   with exact footprints (`footprint.py`: robot 0.6 x 0.55 m incl. wheels, vehicle 1.0 x 0.6 m,
   pedestrian r 0.25 m), and `contact_check.py` attributes each event (robot drove in / agent drove
   in / both closing), together with tracking and prediction state.
5. n = 3 gives wide CIs in rain (e.g. nav_rain truth 3.0 ± 2.5 goals). b1 is extended to seeds 1-5.

### Contact analysis (exact footprints, `contact_check.py b1`)

3 contacts in 24 runs, all of the same kind. Seed 2, pedestrian `ped_2`, t ≈ 41 s, in
agents_dry/wio, agents_rain/truth and agents_rain/wio. The fourth seed-2 agents run
(agents_dry/truth) missed it by 0.17 m.
- `ped_2` is the random walker: 1.0 m/s (faster than the robot's 0.6), heading changed by
  N(0, 40 deg) every second, and it does not avoid the robot. Its path is the same in every
  condition with the same seed, so this is one hard encounter, met four times.
- Not a perception or localisation failure: the walker had been tracked for 20 s, and the pose
  error was 0.03-0.06 m.
- At contact both were closing (walker 0.7-0.8 m/s, robot 0.3-0.4 m/s towards it, commanded
  0.54-0.60). The planner's own prediction already showed a collision (predicted closest
  distance 0.08-0.40 m < r_coll 0.75 m): the constant-velocity prediction catches the walker's
  turn too late.

Offline encounter tests (`/tmp/enc`, flat ground, 100 random walkers with lagging velocity
estimates):
- B1: 4 % contacts, robot at full speed at each contact.
- Graded collision cost + stop/turn escape samples: no improvement (6 %), so this is not an
  MPPI tie-breaking bug. B1 stays as benchmarked.
- One safety radius that grows with prediction time for all agents: +0.4 m/s gives 3 %; +1.0 m/s
  gives 1 %, but then the robot freezes behind an ordinary, predictable pedestrian
  (oblique case: 0/100 goals reached).

So a uniform margin trades safety for freezing. The margin has to depend on how predictable each
agent actually is, learned online from that agent's own prediction errors. That is the case for a
calibrated (conformal) per-agent prediction radius over covariance inflation.
