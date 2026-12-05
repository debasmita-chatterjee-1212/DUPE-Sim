# Months 19-22: anti-freezing planner B4 and reactive agents

## Why

In b3 (the crowded zone enc_dry, 20 seeds) the margin planners froze:

| planner | goals /3 | all 3 | contacts | at fault |
|---|---|---|---|---|
| B1 | 2.75 | 75 % | 19 | 3 |
| B2 | 2.00 | 25 % | 25 | 9 |
| B3 | 1.65 | 0 % | 6 | 0 |
| B3L | 2.20 | 25 % | 13 | 2 |

The progress losses are significant (Holm-corrected). The safety gains of B3/B3L over B1 are
not significant (too few at-fault events in 20 runs). B2 is both slower and less safe than B1.
About three quarters of all contacts were agents walking into a robot that was nearly
stopped, because the agents ignore the robot.

Two changes follow from this:

1. **B4**, a planner that keeps the calibrated margins while it is moving freely and relaxes
   them, in a stated and bounded way, only while it is stuck.
2. **Reactive agents** (the scenario enc_react), so that a contact measures the planner and not
   an agent walking into a parked robot.

## B4 = B3L + two rules (mppi_planner.py)

- **relax: stuck.** A progress monitor tracks the distance to the current goal. If it shrank
  by less than `relax_progress` (0.3 m) over the last `relax_window` (3 s), the relaxation
  level ρ rises at `relax_rate` (0.5 /s, so it reaches 1 in 2 s). With progress, ρ falls back at
  `relax_decay` (0.2 /s).
  - The margin used is (1 − ρ)·rq + ρ·rr, where rr is the tracker's relaxed conformal radius.
  - The hard-margin horizon shrinks from `margin_hard_t` (1.0 s) to `relax_hard_t` (0.5 s).
  - The base collision radius `r_coll` is never relaxed.
- **gate: closing.** An agent whose relative velocity points away from the robot keeps only its
  first-horizon margin, which is its current-position uncertainty. Its margin does not grow
  over the horizon. This is a heuristic relevance filter and is not part of any coverage claim.

The nav log gains a `rho` column. results.csv gains `relax_share` (% of planning steps with
ρ > 0) and `relax_mean`.

## Relaxed conformal radius (object_tracker.py)

A second AgentConformal runs at online α = 0.175 (`conformal_alpha_relaxed`) and adds the same
offline offset (est_err_q, which is a 97.5 % quantile). By the union bound the relaxed radius
covers at least 1 − 0.175 − 0.025 = **80 %** (the strict one covers at least 95 %). It is
published as rr0..rr5 in tracks_state and logged as `rr` in pred_*.csv. pred_eval reports its
coverage (`pred_cov_rr`), so the 80 % can be checked against ground truth.

## Reactive agents (TerrainDynamics.cc, `<reaction>`)

The scenario setting `agent_reaction: {range, clearance, horizon, gain, fov_deg, veh_lat}`
becomes the plugin's `<reaction>` block.

- **Pedestrians.** A pedestrian reacts when the robot is within `range` (4 m) and inside the
  pedestrian's field of view (`fov_deg` 200° around its heading). It predicts the closest
  approach with both moving at constant velocity, up to `horizon` (3 s ahead).
  - If that closest approach is under `clearance` (1.2 m, centre to centre), it sidesteps
    along the separating direction: velocity += gain · (clearance − d_ca) / max(t_ca, 0.5).
    Its speed is capped at 1.2 × its normal speed.
  - Within clearance + 0.3 m it drops any velocity component towards the robot. It never
    walks into it.
- **Vehicles** only brake for a robot in their lane (ahead, lateral offset < `veh_lat` 1 m):
  speed × clamp((distance ahead − 1) / 2, 0, 1).
- The intended heading (waypoint or random walk) is kept, so agents resume their path
  afterwards. The robot's state is ground truth, taken from the plugin's robot link.
- The pose and the agents log now use the direction of actual motion. Without `<reaction>` it
  is the same as before.

The C++ reaction was checked against the Python reference in the offline harness on 20,000
random cases (max difference 5e-10).

## Offline check (crowd harness, no Gazebo)

The harness is a Python copy of enc_dry. It has a perfect robot, a tracker modelled as truth
plus noise, the real AgentConformal, and the real MPPI core. It uses 10 seeds:

| agents | planner | goals /3 | all 3 | contacts | at fault | time (s) | relaxed steps |
|---|---|---|---|---|---|---|---|
| non-reactive | B1 | 3.0 | 10 | 4 | 0 | 74 | - |
| non-reactive | B3 | 1.4 | 2 | 1 | 0 | 142 | - |
| non-reactive | B3L | 2.7 | 7 | 1 | 0 | 112 | - |
| non-reactive | B4 | 3.0 | 10 | 2 | 1 | 112 | 39 % |
| reactive | B1 | 3.0 | 10 | 0 | 0 | 69 | - |
| reactive | B3 | 1.5 | 0 | 0 | 0 | - | - |
| reactive | B3L | 2.9 | 9 | 0 | 0 | 115 | - |
| reactive | B4 | 3.0 | 10 | 0 | 0 | 100 | 35 % |

The harness is easier than Gazebo (B1 is faster and freezes less), but the ordering matches
b3. The two B4 rules both help on their own: relax-only reached 10/10 and gate-only 9/10.
Gazebo decides the real numbers.

## Benchmark b4

The benchmark runs {B1, B3L, B4} × {enc_dry, enc_react} × 40 seeds = 240 runs (~9 h). Seeds run
in order, so an early stop still leaves a balanced, paired set. 20 seeds is the minimum worth
analysing.

bench_analysis.py handles a planner study with several scenarios. Each scenario gets its own
table and its own Holm family, because the conditions differ. It also adds a relaxed-steps
column, draws fig4 per scenario, puts only the planners present in fig5, and silences the
empty-rain-panel warnings. B4's colour is near-black #191919 with a P marker. It is the only
addition that keeps all-pairs CVD separation against the other planners' colours (validated).

## Expected outcomes and what each would mean

- **B4 ≈ B1 on goals, ≈ B3L on contacts:** the anti-freezing rules work. This is the paper's
  planner result.
- **Reactive agents remove most contacts for every planner:** the enc_dry contact numbers
  were mostly an artefact of non-reactive agents. The paper should then report safety on
  enc_react.
- **B4 at-fault contacts ≫ B3L:** relaxing is unsafe in practice. Tighten `relax_hard_t` or
  raise the relaxed coverage (α 0.175 → 0.075, i.e. ≥ 90 %).

## Disruption metric (disruption.py)

With reactive agents the contacts vanish for every planner: the pedestrians do the avoiding. So
safety in enc_react is measured as the cost the robot puts on the agents instead (from the
agents log, the ground-truth robot pose and the run's scenario copy; per run, whole mission):

- **slow_s**, agent-seconds lost to slowing down while the robot is within 4 m (relative to each
  agent's median speed while the robot is > 6 m away). 1.0 = one agent stopped for one second.
- **dev_ms**, lateral offset of the waypoint agents from their own nominal leg (rebuilt from the
  log as the plugin moves them: from the waypoint switch point straight to the next waypoint),
  beyond 0.1 m, integrated over time (m x s); **dev_max** = the largest offset.
- **intrude_s**, pedestrian-seconds with the robot footprint within 0.5 m of the pedestrian's
  body (personal space; exact footprints).

Check: in enc_dry (agents ignore the robot) slow_s and dev_ms must be ~0. In the offline harness
they are exactly 0. Totals are per mission, so a planner that takes longer is exposed for longer.
That is intended: it is the cost of getting the job done.

`disruption.py b4` scores the existing runs and adds the columns to results.csv (no
re-simulation). New runs get them from bench_run.py automatically. bench_analysis.py adds a
disruption table and paired tests per scenario, and fig6_disruption.

## b4 disruption results and the two fixes for b5

b4 (`disruption.py b4`, old logs without intent): path deviation passed its check (0.00 in
enc_dry). In enc_react: B1 5.0, B3L 5.0, B4 3.6 m·s (B4 − B1 p = 0.30 Holm). Slowing failed
its check: 15–17 agent-s in enc_dry, where agents ignore the robot. The cause is agents slowing
for slopes and waypoints. The rough enc_react − enc_dry difference was B1 ≈ 6.3, B3L ≈ 1.6,
B4 ≈ 3.7 agent-s. Personal-space time in enc_react is ~0.1 s for every planner.

Fixes for the frozen benchmark **b5** (= b4 design, 240 runs):

1. **Intent logging (TerrainDynamics.cc).** The agents log gains `intent_heading` and
   `intent_speed`: the motion the agent would have had without reacting (terrain and waypoint
   effects included). disruption.py then uses:
   - `slow_s` = ∫ max(0, 1 − v / v_intent) dt
   - `deflect_m` = ∫ |v_actual − v_intent| dt

   Both are counted while the robot is within 4.5 m, since agents react within 4 m. Without
   reaction they are exactly 0, which the offline check confirms. Old logs fall back to the
   b4 method.
2. **Size-aware collision radius (object_tracker.py + mppi_planner.py, `size_aware`).**
   - The tracker publishes `ext`, a running maximum (decay 0.98 /s, cap 0.6 m) of each
     cluster's half-extent. Unit check: a pedestrian reads 0.25 m and a vehicle seen on two
     faces reads 0.75 m before the cap. ext is also logged in tracks_*.csv.
   - Per track, the planner uses r_coll = max(0.75, 0.41 + ext + 0.1), and r_safe grows by
     the same amount. Pedestrians are unchanged; vehicles get about 1.1 m (true worst case
     0.99 m).
   - It is on for all three planners in b5.
