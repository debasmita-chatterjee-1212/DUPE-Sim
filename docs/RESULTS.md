# Results (b1: localisation study, 40 runs; b2: planner study, 80 runs; 2026-12-01)

> [!NOTE]
> This document preserves intermediate experimental
> findings from the development of DUPE-Sim.
> These findings may differ from the final experimental
> report and should not be treated as the definitive
> results of the completed research campaign.
>
> See the [final results overview](../results/README.md)
> and [statistical report](../results/report.md).


Full tables: `~/dupe_sim_logs/bench/analysis/report.md`. Methods: `docs/analysis.md`.

## 1. Localisation x weather (b1, planner B1, 10 runs per cell)

| | dry, oracle | dry, own (WIO) | rain, oracle | rain, own |
| --- | --- | --- | --- | --- |
| goals /4 | 4.00 | 4.00 | 3.00 | 2.90 |
| full success | 100 % | 100 % | 30 % | 0 % |
| drift % | 0.1 | 0.2 | 0.0 | 4.9 |
| map 2sig | 99 % | 93 % | 95 % | 38 % |

- Weather dominates task success: rain costs 1.05 goals [0.80, 1.30] and 85 points of full
  success; the mud goal fails even with the oracle pose.
- Own localisation degrades only in rain: weather x localisation interaction on drift
  +4.8 points [3.7, 5.8] and on map calibration -51 points [-55, -48]. In the dry own localisation
  costs 0.1 points of drift and 6 points of map coverage.
- With the oracle pose the rain map stays calibrated (95 %), so the map's overconfidence in rain
  comes from pose drift, not from the LiDAR rain model.
- On full success the interaction is suggestive (-0.30 [-0.60, 0.00], p = 0.05); on goals
  reached it is not significant (-0.10 [-0.60, 0.40]).

## 2. Calibration (b2, all planners, own localisation)

Agent prediction (678 286 predictions, robot-relative, 0.1-2.5 s ahead):

| radius | coverage (target 95 %) | per horizon | mean radius |
| --- | --- | --- | --- |
| Kalman covariance | 85 % | 71-90 % | 0.97 m |
| covariance + process noise | 94 % | 72-100 % (under at short, over at long horizons) | 3.05 m (7.85 m at 2.5 s) |
| online conformal + offline offset | **97 %** | **96-100 %** | 2.10 m |

The conformal radius is the only one at or above target at every horizon. At 2.5 s it is 3.9 m,
against a true 95 % error of 3.3 m (covariance + process noise: 7.85 m).

Map (paired, per run): dry 92 % -> 92 % (+0.1, untouched); rain 38 % -> 58 % (+19.9 [17.4, 22.4]).
A clear but partial correction: innovation-based calibration sees only the part of the
pose-induced error where the current scan disagrees with the older map.

## 3. Planners (b2, paired by scenario x seed, 20 pairs; 10 with agents)

| planner | goals /4 | at-fault contacts / agent run | contacts / agent run | time, agents + dry |
| --- | --- | --- | --- | --- |
| B1 nominal | 3.40 | 0.20 | 0.30 | 158 s (3 of 5 completed) |
| B2 covariance | 3.45 | 0.00 | 0.40 | 141 s |
| B3 conformal | 3.35 | 0.20 | 0.30 | 191 s |
| B3L conformal, lighter | 3.45 | 0.10 | 0.50 | 139 s |

- No planner difference is statistically significant after Holm correction. Goals are within
  ±0.1. Contacts are rare (0-5 events per planner in 10 agent runs), so the benchmark cannot
  resolve contact rates. B3 is slower than B2 (+22 s) and B3L (+25 s, p = 0.046 unadjusted),
  which fits the offline finding that the full margins cost time.
- Trends, not claims: the margin planners raise the minimum clearance to agents (B3 +0.58 m,
  B3L +0.71 m vs B1; CIs include 0), and B1 is the only planner that missed goals
  with agents in the dry (2 timeouts in 5).
- The safety question needs an encounter-dense benchmark (many more close interactions per
  run): see the next step.

## Limitations

- Stationary drift on flat ground (no LiDAR zero-velocity update): one run reached 11 m pose
  error while stuck on flat mud.
- Map calibration only partially corrects rain miscalibration (58 % vs 95 %).
- LiDAR rain strengths are not calibrated against real sensors; the IMU is noise-free.
- Agents do not react to the robot, so some contacts cannot be avoided ("agent drove in").
- One terrain failure (B2 climbed onto a 24 deg slope and stuck), independent of agents.
- No external baseline (e.g. Nav2 MPPI).
