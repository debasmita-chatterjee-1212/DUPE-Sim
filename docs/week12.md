# Week 12: uncertainty-aware planners B2 and B3 (conformal), map calibration

## Planners (same MPPI core; `planner:` overrides `margin`, `map_unc`)

| | agent margin (added to r_safe and r_coll along the horizon) | map uncertainty cost |
| --- | --- | --- |
| B1 | none (track means only) | none |
| B2 | 95 % radius of the tracker's Kalman covariance, propagated h s ahead (`rc`) | w_unc * min(1, 2 sigma / 0.3 m), raw map sigma |
| B3 | per-track online conformal 95 % quantile of past prediction errors (`rq`) | same, with the calibrated sigma (`sigma_cal`) |

## Calibration (dupe_sim_perception/conformal.py)

Both use adaptive conformal inference in quantile-tracking form, q <- q + eta (miss - alpha),
with alpha = 0.05. Its long-run miss rate is alpha for any score distribution, and it follows
changing conditions. No ground truth is used online.

- Agents: at every scan, each confirmed track's constant-velocity prediction for h = 0.1, 0.5,
  ..., 2.5 s is stored. When it matures, it is scored against that track's position then, and
  the track's own quantile per horizon is updated (new tracks start from the pooled quantile).
  Published as rq0..rq5 on tracks_state, next to the covariance radii rc0..rc5.
- Map: per scan, the normalised innovations |zbar - mu| / (1.96 sqrt(var + r)) of cells first
  seen >= 2 s earlier give one scale c (>= 1). Pose drift makes old cells disagree with the
  new scan, which raises c. The calibrated sigma is sqrt(c^2 (var + r) - r), published as an extra
  field sigma_cal; c is logged in reg.csv (calib) and in the snapshots.

## Offline results

Encounter test (`/tmp/enc/enc2.py`): Kalman tracker on noisy detections (0.1 m), 20 seeds per
case; coverage of the 2.5 s prediction against ground truth.

| case | 2.5 s coverage: covariance / cov. + process noise / conformal | radius (m) | contacts B1 / B2 / B2+q / B3 | time to goal B1 / B3 |
| --- | --- | --- | --- | --- |
| random walker | 58 / 100 / 81 % | 1.55 / 7.8 / 2.6 | 2 / 1 / 0 / 0 | 36.6 / 40.1 s |
| oblique pedestrian | 100 / 100 / 95 % | 1.55 / 7.8 / 0.87 | 0 / 0 / 0 / 0 | 36.5 / 37.3 s |
| crossing | 100 / 100 / 95 % | 1.55 / 7.8 / 0.84 | 0 / 0 / 0 / 0 | 35.8 / 35.8 s |
| vehicle head-on | 100 / 100 / 95 % | 1.55 / 7.8 / 0.91 | 0 / 0 / 0 / 0 | 36.9 / 38.0 s |

- The covariance radius is the same for every agent (it reflects the filter's state, not the
  agent): too small for the walker, more than needed for the rest.
- With process noise it is 7.8 m and the robot freezes (oblique: 9/20 goals, 67 s). So B2 uses the
  covariance without process noise (`cov_process: false`).
- Conformal radii adapt per agent: 95 % on predictable agents with roughly half the
  covariance radius; on the walker they grow to 2.6 m and reach 81 % within a single short run
  (the quantile catches up with a lag of h seconds).

Map calibration (mapper harness, rain-like LiDAR):
- no slip: c stays 1.0 and 2sig stays at 100 % (it does no harm);
- wheel over-count x1.6 with horizontal registration off (pose drift up to 4.9 m): robot-relative
  2sig 5-45 % raw becomes 54-84 % calibrated (c ~ 3-4).

It closes most of the gap but not all of it. The innovations only see the disagreement between
the current scan and the older map; the rest of the error is self-consistent.

## Evaluation

- `pred_eval.py`: coverage and mean radius per horizon for rc / rcq / rq against true agent
  positions (per run, or `--bench b1` pooled).
- `emap_eval.py`: adds calibrated columns (c, sigma_cal, 2sig_cal).
- Benchmark: `b1` now holds B1, B2 and B3. `bench_summary` shows map_2sig_cal and pred coverage
  (covariance / conformal).

## B1 with 5 seeds (2026-11-30)

| weather | loc | goals /4 | full | map 2sig | track 2sig |
| --- | --- | --- | --- | --- | --- |
| dry | truth | 4.0 ± 0.0 | 100 % | 99 % | 48 % |
| dry | wio | 4.0 ± 0.0 | 100 % | 93 % | 48 % |
| rain | truth | 3.0 ± 0.6 | 30 % | 95 % | 44 % |
| rain | wio | 2.9 ± 0.2 | 0 % | 38 % | 44 % |

- With 5 seeds the rain goal counts are close (3.0 vs 2.9), but full success (30 % vs 0 %) and map
  calibration (95 % vs 38 %) still separate oracle and own localisation.
- Contacts (5 in 40 runs, exact footprints):
  - 3 are the seed-2 walker at t ≈ 41 s, robot moving towards it (as before);
  - 2 are new: seed 4, agents_rain/wio at t = 213 and 225 s. The robot was stuck in the mud
    (0.03 m/s) and the walker walked into it ("agent drove in"). It was not tracked, because the
    walker was inside the tracker's own-body filter box at contact distance. This is passive
    contact: the robot was standing still.

## Gazebo check: B3 on the seed-2 walker encounter (nav_agents_rain, wio)

- 0 contacts (B1: contact in 3 of the 4 seed-2 agents runs), 3/4 goals (the mud goal again).
- First prediction coverage (pred_eval, world frame): conformal 55-84 % per horizon,
  covariance 71-87 %. That evaluation was flawed. It compared world positions, so the
  robot's own drift (several metres late in a rain/wio run) counted as prediction error,
  although the planner plans in the same drifting frame. pred_eval is now robot-relative, like
  track_eval.
- A real gap remains even so. The online score compares predictions with the tracker's *own
  later estimate*, which is smoothed and lags the true agent (true 95 % error already 0.57 m at
  h = 0.1 s in the first evaluation). The tracker's error vs the truth cannot be seen online.

Fix (split + adaptive conformal, union bound):
- the online part runs at alpha = 0.025 (prediction vs later estimate, per track, adaptive);
- the offline part is the 97.5 % quantile of the tracker's robot-relative position error vs
  ground truth from calibration runs (`calib_tracker.py b1`: B1 dry runs, so rain is a shift
  the calibration has not seen). It is stored in ~/.dupe_sim/tracker_calib.yaml and added to
  the radius by object_tracker.
- radius = online quantile + offline quantile, so coverage is >= 95 % if each part holds.
- `pred_eval.py --add X` previews an offset on existing logs.

## Check run with the offset (Gazebo, B3, nav_agents_rain/wio seed 2)

- Prediction coverage, robot-relative: conformal 96-100 % at every horizon (97 % overall; mean
  radius 2.08 m). Covariance 78-89 % (0.88 m); covariance + process noise 95 % but 3.00 m mean
  (7.8 m at 2.5 s).
- But 1/4 goals (B1 on the same seed: 3/4). Leg 0 took 75 s instead of 31 s at full speed:
  a detour, not freezing. The robot then met the rain on leg 1 and got stuck in the mud
  (84 s stuck, eff 0.31), with one contact while stuck.
- Cause: the margin (up to 3.8 m at 2.5 s) was added both to the hard collision radius over the
  whole horizon and to the soft repulsion radius (r_safe 1.5 m), so the robot kept about 5 m from
  where agents might be in 2.5 s.

Offline multi-agent test (`/tmp/enc/enc3.py`; walker + 2 pedestrians + vehicle, 100 seeds):

| planner | contacts | gaps < 0.2 m | mean time to goal |
| --- | --- | --- | --- |
| B1 | 2 | 5 | 37.3 s |
| B2 (covariance) | 3 | 4 | 41.7 s |
| B3 (full margin, hard over whole horizon, full soft) | 0 | 1 | 44.9 s |
| B3L (hard margin only for 1 s, half soft) | 1 | 3 | 40.3 s |
| hard margin only, no soft | 2 | 5 | 38.3 s |

B3 and B3L are two operating points of the same calibrated margins (safety vs time). Both
beat B2: B3L is faster with fewer contacts, and B3 has no contacts. B3L is added to b1 as a fourth
planner (`margin_soft: 0.5, margin_hard_t: 1.0`); the defaults leave B1-B3 unchanged.

## b1 batch: B2 and B3, wio, seeds 1-3 (2026-11-30)

(B1 rows in b1 pool truth + wio and seeds 1-5; compare B2/B3 against B1 wio.)

| planner | weather / agents | goals /4 | full | t_done | contact events (in b1) | map 2sig raw -> cal |
| --- | --- | --- | --- | --- | --- | --- |
| B2 | dry / mixed | 4.0 | 100 % | 137 s | 0 | 90 -> 90 % |
| B2 | dry / none | 3.7 | 67 % | 98 s | - | 92 -> 92 % |
| B2 | rain / mixed | 3.0 | 0 % | - | 2 | 36 -> 62 % |
| B2 | rain / none | 3.0 | 0 % | - | - | 38 -> 53 % |
| B3 | dry / mixed | 3.7 | 67 % | 214 s | 0 | 88 -> 88 % |
| B3 | dry / none | 4.0 | 100 % | 119 s | - | 87 -> 88 % |
| B3 | rain / mixed | **1.0** | 0 % | - | 4 | 33 -> 47 % |
| B3 | rain / none | 3.0 | 0 % | - | - | 35 -> 51 % |

Findings:
1. Prediction coverage over 12 agent runs (pred_eval --bench b1, robot-relative), conformal
   96-100 % at every horizon, 97 % overall, mean radius 2.15 m. Kalman covariance 74-89 % (0.94 m).
   Covariance + process noise 94 % but 3.03 m (7.8 m at 2.5 s). The calibration claim holds in
   Gazebo.
2. Map calibration: dry maps are left alone (88-92 %). In rain the 2sig rises from 33-38 % to
   47-62 %, a real but partial correction (as offline).
3. B3 in nav_agents_rain: 1/4 in all three seeds. The margins (2.1 m mean, ~4 m at 2.5 s)
   force detours (leg 0: 48-75 s vs B1 31 s), the robot meets the rain on worse ground and
   gets stuck (s1: leg 1 eff 0.13, 161 s stuck). B3 in nav_agents_dry is slow too (214 s).
4. Contacts with large margins: B2 s2 (2, both closing) and B3 s3 (veh_2, both closing). The
   planner's predicted clearance was negative (-0.5 to -0.6 m): every sample violated the widened
   radius, so the flat lethal penalty tied them all and the goal term decided (the tie seen in
   the B1 analysis, but now frequent, because wide margins make the constraint infeasible). The
   other B3 contacts were the walker walking into a stationary or retreating robot.
5. B2 nav_dry s2 (no agents): 3/4. On leg 3 the robot climbed onto a slope (pitch 24 deg, 124 s
   above 15 deg) and got stuck. A terrain failure, not agent related; B1 and B3 passed that
   seed.

Response, MPPI core v2 for every planner: graded violation cost w_coll = 2000 (deeper and earlier
violations cost more), so an infeasible constraint still orders the samples. Offline (slow robot,
eff 0.35, 4 agents, 40 seeds): the same number of contacts (3/40, the agents are faster and do
not avoid), but the robot was never moving into the agent at contact (8 at-fault contact
steps -> 0). Contacts are now reported as events with the at-fault count (robot closing
> 0.1 m/s). New benchmark b2 = B1, B2, B3, B3L on core v2, wio, seeds 1-3 (48 runs); b1 stays
as the localisation study.

## b2 results: core v2, wio, seeds 1-3 (2026-11-30)

| planner | agents dry: goals / t_done | agents rain: goals | contact events (at fault) | rain map 2sig raw -> cal |
| --- | --- | --- | --- | --- |
| B1 | 3.7 / 156 s (1 timeout) | 3.3 | 2 (2) | 35-42 -> 54-58 % |
| B2 | 4.0 / 143 s | 2.7 | 1 (0) | 36-41 -> 52-60 % |
| B3 | 4.0 / 186 s | 2.7 | 2 (1, robot at 0.12 m/s) | 34-37 -> 46-67 % |
| B3L | 4.0 / 136 s | 2.7 | 1 (0) | 34-39 -> 55-62 % |

No agents, dry: all planners 4/4 in 97-104 s. Rain goals (2.7-3.3) are limited by the
mud goal for every planner, and the differences are within the CIs at n = 3.

Findings:
1. Safety: B1's two contacts are both its fault: the seed-2 walker at t = 41 s, robot
   driving at it (0.3 m/s towards). All margin planners avoid that encounter. Their
   remaining contacts are agents walking or driving into a stationary or retreating robot, except
   one B3 vehicle contact with the robot closing at only 0.12 m/s.
2. Efficiency: with agents in the dry, B3L is the fastest planner (136 s, 0 contacts); B3 is
   the most cautious (186 s). Core v2 removed B3's rain collapse (1/4 in core v1, now 2.7/4).
3. Prediction coverage (24 agent runs): conformal 96-100 % at every horizon (97 % overall,
   mean 2.11 m); covariance 71-90 % (85 %, 0.97 m); covariance + process noise 94 %, but with
   3.05 m mean and 7.85 m at 2.5 s. Reproduces b1.
4. Map calibration in rain: 2sig 34-42 % -> 46-67 %; the dry maps are unchanged.
5. New failure mode (B3L nav_rain s3): on the mud leg the robot crawled at eff 0.16 and was
   stuck for 44 s on flat mud. Registration has nothing to match there, so the slip estimate is
   held at its last value. The robot counted spinning wheels as motion and its own pose was
   11.4 m off by the end: it truly passed the goal but believed it had not (4/4 true, 3/4
   believed, drift 20.7 %). This is a zero-velocity observability gap. A possible fix: detect
   standstill from scan-to-scan range change (a LiDAR zero-velocity update) and set slip to 0.
   It is left as a stated limitation, since it affects all planners alike.
